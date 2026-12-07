/**
 * @file local_channel.h
 * Tier 0: Process-local / RTOS-local non-trivial C++ object channel
 * (`ObjectRing<T>` & `LocalTopic<T>`), strictly locked to `Scope::kProcess`.
 *
 * Designed for types that CANNOT be serialized across processes or physical
 * links — e.g. structs containing raw C function pointers (`void(*)()`),
 * `std::function`, raw pointers (`T*`), `std::shared_ptr`, `std::unique_ptr`,
 * OS handles, or non-trivial C++ classes with custom constructors/destructors.
 *
 * Capabilities:
 *   - Full placement-new construction (`Publish`, `Emplace`) & deterministic `~T()`
 *   - Supports both copyable objects (N-subscriber broadcast + competing groups)
 *     and move-only objects (`std::unique_ptr`, via `TryTakeMove`)
 *   - Same-topic mixed `kStrict` / `kBestEffort` subscribers
 *   - `RetentionPolicy::kAtLeastOneConsumed` & Kafka competing `ConsumerGroup`
 *   - `OverflowPolicy::kOverwriteOldest` / `kRejectNew`, `Durability`, `StartPosition`,
 *     `Lifespan` (`SetMaxAgeNs`), and blocking `WaitForData` / `Take`
 *   - Zero STL containers, zero exceptions, zero RTTI (uses `umx::pal` only)
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <atomic>
#include <new>
#include <type_traits>
#include <utility>

#include <umx/channel_header.h>
#include <umx/types.h>
#include <umx_pal/pal.h>

namespace umx {

struct LocalChannelConfig {
  uint32_t queue_depth{8u};
  OverflowPolicy overflow{OverflowPolicy::kOverwriteOldest};
  Durability durability{Durability::kTransientLocal};
  RetentionPolicy retention{RetentionPolicy::kDefault};
  uint32_t max_tracked_consumers{16u};
};

/// Compile-time descriptor for a process-local (never cross-process/exported)
/// non-trivial object topic.
template <typename T>
struct LocalTopic {
  static_assert(std::is_destructible<T>::value,
                "umx::LocalTopic<T> requires destructible type T");
  static constexpr Scope kScope = Scope::kProcess;
  using MessageType = T;

  const char *path;
  LocalChannelConfig config;

  constexpr explicit LocalTopic(
      const char *p, LocalChannelConfig cfg = LocalChannelConfig{}) noexcept
      : path(p), config(cfg) {}
};

template <typename T>
class ObjectReader;

/// Process-local / RTOS-local ring buffer for arbitrary non-trivial C++ objects.
/// Physically cannot be placed in SHM or exported across `umx_link`.
template <typename T>
class ObjectRing {
 public:
  static_assert(std::is_destructible<T>::value,
                "umx::ObjectRing<T> requires destructible type T");
  static constexpr Scope kScope = Scope::kProcess;
  static constexpr uint32_t kMaxGroups = 16u;

  ObjectRing() noexcept = default;
  explicit ObjectRing(const LocalChannelConfig &cfg) noexcept {
    (void)Init(cfg);
  }

  ~ObjectRing() noexcept { Destroy(); }

  ObjectRing(const ObjectRing &) = delete;
  ObjectRing &operator=(const ObjectRing &) = delete;

  umx_err Init(const LocalChannelConfig &cfg = LocalChannelConfig{}) noexcept {
    Destroy();
    if (cfg.queue_depth == 0u || cfg.queue_depth > 65536u) {
      return UMX_ERR_INVALID;
    }
    const uint32_t qd = RoundUpPow2(cfg.queue_depth);
    const size_t align = alignof(Slot) > 64u ? alignof(Slot) : size_t{64};
    auto *mem =
        static_cast<Slot *>(pal::AllocAligned(sizeof(Slot) * qd, align));
    if (!mem) {
      return UMX_ERR_NO_MEM;
    }
    for (uint32_t i = 0u; i < qd; ++i) {
      ::new (mem + i) Slot{};
    }

    slots_ = mem;
    capacity_ = qd;
    mask_ = qd - 1u;
    cfg_ = cfg;
    cfg_.queue_depth = qd;
    write_seq_ = 0u;
    published_count_ = 0u;
    floor_seq_ = 0u;
    consumed_seq_ = 0u;
    active_subs_ = 0u;
    for (uint32_t i = 0u; i < kMaxGroups; ++i) {
      consumers_[i] = TrackedConsumer{};
    }
    return UMX_OK;
  }

  void Destroy() noexcept {
    if (!slots_) return;
    {
      pal::LockGuard<pal::Mutex> lk(mu_);
      for (uint32_t i = 0u; i < capacity_; ++i) {
        if (slots_[i].occupied) {
          slots_[i].Ptr()->~T();
          slots_[i].occupied = false;
        }
        slots_[i].~Slot();
      }
      pal::FreeAligned(slots_);
      slots_ = nullptr;
      capacity_ = 0u;
      mask_ = 0u;
    }
  }

  bool valid() const noexcept { return slots_ != nullptr; }
  explicit operator bool() const noexcept { return valid(); }
  uint32_t capacity() const noexcept { return capacity_; }

  uint32_t SubscriberCount() const noexcept {
    pal::LockGuard<pal::Mutex> lk(mu_);
    return active_subs_;
  }

  /// Publish by copy (available when T is copy-constructible).
  template <typename U = T,
            typename std::enable_if<std::is_copy_constructible<U>::value,
                                    int>::type = 0>
  umx_err Publish(const T &value, uint64_t stamp_ns = 0u, uint16_t flags = 0u,
                  uint32_t source_id = 0u) noexcept {
    return Emplace(stamp_ns, flags, source_id, value);
  }

  /// Publish by move (available when T is move-constructible).
  template <typename U = T,
            typename std::enable_if<std::is_move_constructible<U>::value,
                                    int>::type = 0>
  umx_err Publish(T &&value, uint64_t stamp_ns = 0u, uint16_t flags = 0u,
                  uint32_t source_id = 0u) noexcept {
    return Emplace(stamp_ns, flags, source_id, std::move(value));
  }

  /// Construct T in-place inside the ring slot (zero intermediate object copy).
  template <typename... Args>
  umx_err Emplace(uint64_t stamp_ns, uint16_t flags, uint32_t source_id,
                  Args &&...args) noexcept {
    if (!valid()) return UMX_ERR_INVALID;
    {
      pal::LockGuard<pal::Mutex> lk(mu_);
      uint64_t min_protected = write_seq_;
      if (HasBackpressureFloorLocked(&min_protected)) {
        if (write_seq_ - min_protected >= capacity_) {
          return UMX_ERR_FULL;
        }
      }

      const uint64_t seq = write_seq_;
      Slot &slot = slots_[seq & mask_];
      if (slot.occupied) {
        slot.Ptr()->~T();
        slot.occupied = false;
      }

      ::new (static_cast<void *>(&slot.storage)) T(std::forward<Args>(args)...);
      const uint64_t now_ns = pal::MonotonicTimeNs();
      slot.occupied = true;
      slot.moved_out = false;
      slot.consumed = false;
      slot.seq = seq;
      slot.meta.seq = static_cast<uint32_t>(seq & detail::kSeqMask);
      slot.meta.epoch = 1u;
      slot.meta.published_ns = now_ns;
      slot.meta.stamp_ns = (stamp_ns != 0u) ? stamp_ns : now_ns;
      slot.meta.source_id = source_id;
      slot.meta.payload_len = static_cast<uint32_t>(sizeof(T));
      slot.meta.flags = flags;

      ++write_seq_;
      ++published_count_;
    }
    cv_.NotifyAll();
    return UMX_OK;
  }

 private:
  friend class ObjectReader<T>;

  struct Slot {
    typename std::aligned_storage<sizeof(T), alignof(T)>::type storage;
    SampleMeta meta{};
    uint64_t seq{0u};
    bool occupied{false};
    bool moved_out{false};
    bool consumed{false};

    T *Ptr() noexcept { return reinterpret_cast<T *>(&storage); }
    const T *Ptr() const noexcept {
      return reinterpret_cast<const T *>(&storage);
    }
  };

  struct TrackedConsumer {
    bool active{false};
    bool is_strict{false};
    uint32_t group_id{0u};
    uint32_t members{0u};
    uint64_t cursor{0u};
  };

  static uint32_t RoundUpPow2(uint32_t v) noexcept {
    if (v <= 1u) return 1u;
    --v;
    v |= v >> 1u;
    v |= v >> 2u;
    v |= v >> 4u;
    v |= v >> 8u;
    v |= v >> 16u;
    return v + 1u;
  }

  void AdvanceConsumedLocked() noexcept {
    while (consumed_seq_ < write_seq_) {
      const Slot &s = slots_[consumed_seq_ & mask_];
      if (s.occupied && s.seq == consumed_seq_ && s.consumed) {
        ++consumed_seq_;
      } else {
        break;
      }
    }
  }

  bool HasBackpressureFloorLocked(uint64_t *out_min) noexcept {
    bool has_floor = false;
    uint64_t min_seq = write_seq_;

    bool any_strict = false;
    for (uint32_t i = 0u; i < kMaxGroups; ++i) {
      if (consumers_[i].active && consumers_[i].is_strict) {
        any_strict = true;
        if (!has_floor || consumers_[i].cursor < min_seq) {
          min_seq = consumers_[i].cursor;
          has_floor = true;
        }
      }
    }

    if (!any_strict && cfg_.overflow == OverflowPolicy::kRejectNew) {
      if (!has_floor || floor_seq_ < min_seq) {
        min_seq = floor_seq_;
        has_floor = true;
      }
    }

    if (cfg_.retention == RetentionPolicy::kAtLeastOneConsumed) {
      AdvanceConsumedLocked();
      if (!has_floor || consumed_seq_ < min_seq) {
        min_seq = consumed_seq_;
        has_floor = true;
      }
    }

    if (out_min) *out_min = min_seq;
    return has_floor;
  }

  uint64_t ComputeInitialCursorLocked(StartPosition sp) const noexcept {
    if (sp == StartPosition::kFromCurrent) return write_seq_;
    if (sp == StartPosition::kFromLatest) {
      return published_count_ > 0u ? (write_seq_ - 1u) : write_seq_;
    }
    if (sp == StartPosition::kFromEarliest) {
      if (published_count_ == 0u) return write_seq_;
      return write_seq_ > capacity_ ? (write_seq_ - capacity_) : 0u;
    }

    // StartPosition::kAuto
    if (cfg_.retention == RetentionPolicy::kAtLeastOneConsumed &&
        published_count_ > 0u && consumed_seq_ < write_seq_ &&
        (write_seq_ - consumed_seq_) <= capacity_) {
      return consumed_seq_;
    }
    if (cfg_.durability == Durability::kTransientLocal &&
        published_count_ > 0u) {
      if (cfg_.overflow == OverflowPolicy::kRejectNew &&
          floor_seq_ < write_seq_ && (write_seq_ - floor_seq_) <= capacity_) {
        return floor_seq_;
      }
      return write_seq_ - 1u;
    }
    return write_seq_;
  }

  mutable pal::Mutex mu_{};
  pal::CondVar cv_{};
  Slot *slots_{nullptr};
  uint32_t capacity_{0u};
  uint32_t mask_{0u};
  LocalChannelConfig cfg_{};
  uint64_t write_seq_{0u};
  uint64_t published_count_{0u};
  uint64_t floor_seq_{0u};
  uint64_t consumed_seq_{0u};
  uint32_t active_subs_{0u};
  TrackedConsumer consumers_[kMaxGroups]{};
};

/// Subscriber endpoint attached to a process-local `ObjectRing<T>`.
template <typename T>
class ObjectReader {
 public:
  ObjectReader() noexcept = default;
  ~ObjectReader() noexcept { Close(); }

  ObjectReader(const ObjectReader &) = delete;
  ObjectReader &operator=(const ObjectReader &) = delete;

  ObjectReader(ObjectReader &&other) noexcept
      : ring_(other.ring_),
        policy_(other.policy_),
        group_id_(other.group_id_),
        is_strict_(other.is_strict_),
        cursor_(other.cursor_),
        dropped_count_(other.dropped_count_),
        max_age_ns_(other.max_age_ns_),
        expired_count_(other.expired_count_),
        consumer_slot_(other.consumer_slot_) {
    other.ring_ = nullptr;
    other.consumer_slot_ = -1;
  }

  ObjectReader &operator=(ObjectReader &&other) noexcept {
    if (this != &other) {
      Close();
      ring_ = other.ring_;
      policy_ = other.policy_;
      group_id_ = other.group_id_;
      is_strict_ = other.is_strict_;
      cursor_ = other.cursor_;
      dropped_count_ = other.dropped_count_;
      max_age_ns_ = other.max_age_ns_;
      expired_count_ = other.expired_count_;
      consumer_slot_ = other.consumer_slot_;
      other.ring_ = nullptr;
      other.consumer_slot_ = -1;
    }
    return *this;
  }

  umx_err Bind(ObjectRing<T> &ring,
               ConsumePolicy policy = ConsumePolicy::kSequential) noexcept {
    SubscribeOptions opts{};
    opts.consume = policy;
    return Bind(ring, opts);
  }

  umx_err Bind(ObjectRing<T> &ring, const SubscribeOptions &opts) noexcept {
    if (!ring.valid()) return UMX_ERR_INVALID;
    const bool eff_strict =
        (opts.delivery == DeliveryMode::kStrict) ||
        (opts.delivery == DeliveryMode::kAuto &&
         ring.cfg_.overflow == OverflowPolicy::kRejectNew);
    if (eff_strict && opts.consume == ConsumePolicy::kLatest) {
      return UMX_ERR_INVALID;
    }

    Close();
    pal::LockGuard<pal::Mutex> lk(ring.mu_);
    int8_t slot_idx = -1;
    uint64_t init_cur = ring.ComputeInitialCursorLocked(opts.start_pos);

    if (eff_strict || opts.group_id != 0u) {
      if (opts.group_id != 0u) {
        for (uint32_t i = 0u; i < ObjectRing<T>::kMaxGroups; ++i) {
          auto &c = ring.consumers_[i];
          if (c.active && c.group_id == opts.group_id) {
            if (c.is_strict != eff_strict) {
              return UMX_ERR_QOS_MISMATCH;
            }
            ++c.members;
            slot_idx = static_cast<int8_t>(i);
            init_cur = c.cursor;
            break;
          }
        }
      }
      if (slot_idx < 0) {
        for (uint32_t i = 0u; i < ObjectRing<T>::kMaxGroups; ++i) {
          auto &c = ring.consumers_[i];
          if (!c.active) {
            c.active = true;
            c.is_strict = eff_strict;
            c.group_id = opts.group_id;
            c.members = 1u;
            c.cursor = init_cur;
            slot_idx = static_cast<int8_t>(i);
            break;
          }
        }
        if (slot_idx < 0) {
          return UMX_ERR_BUSY;
        }
      }
    }

    ++ring.active_subs_;
    ring_ = &ring;
    policy_ = opts.consume;
    group_id_ = opts.group_id;
    is_strict_ = eff_strict;
    cursor_ = init_cur;
    dropped_count_ = 0u;
    expired_count_ = 0u;
    consumer_slot_ = slot_idx;
    return UMX_OK;
  }

  void Close() noexcept {
    if (!ring_) return;
    pal::LockGuard<pal::Mutex> lk(ring_->mu_);
    if (consumer_slot_ >= 0) {
      auto &c = ring_->consumers_[consumer_slot_];
      if (c.active) {
        if (c.members > 1u) {
          --c.members;
        } else {
          c = typename ObjectRing<T>::TrackedConsumer{};
        }
      }
      consumer_slot_ = -1;
    }
    if (ring_->active_subs_ > 0u) {
      --ring_->active_subs_;
    }
    ring_ = nullptr;
    is_strict_ = false;
    group_id_ = 0u;
  }

  bool valid() const noexcept { return ring_ != nullptr; }
  explicit operator bool() const noexcept { return valid(); }

  void SetMaxAgeNs(uint64_t max_age_ns) noexcept { max_age_ns_ = max_age_ns; }
  uint64_t max_age_ns() const noexcept { return max_age_ns_; }
  uint64_t dropped_count() const noexcept { return dropped_count_; }
  uint64_t expired_count() const noexcept { return expired_count_; }
  uint32_t group_id() const noexcept { return group_id_; }
  bool is_strict() const noexcept { return is_strict_; }

  bool HasData() const noexcept {
    if (!ring_) return false;
    pal::LockGuard<pal::Mutex> lk(ring_->mu_);
    return HasDataLocked();
  }

  umx_err WaitForData(int64_t timeout_ns,
                      const std::atomic<bool> *cancel = nullptr) const noexcept {
    if (!ring_) return UMX_ERR_INVALID;
    pal::UniqueLock<pal::Mutex> lk(ring_->mu_);
    if (HasDataLocked()) return UMX_OK;
    if (cancel && cancel->load(std::memory_order_acquire)) {
      return UMX_ERR_CANCELED;
    }
    if (timeout_ns == 0) return UMX_ERR_TIMEOUT;

    const bool infinite = (timeout_ns < 0);
    const uint64_t deadline =
        infinite ? UINT64_MAX
                 : (pal::MonotonicTimeNs() + static_cast<uint64_t>(timeout_ns));
    while (!HasDataLocked()) {
      if (cancel && cancel->load(std::memory_order_acquire)) {
        return UMX_ERR_CANCELED;
      }
      if (infinite) {
        ring_->cv_.WaitForNs(ring_->mu_, 5ULL * pal::kNsPerMs);
      } else {
        const uint64_t now = pal::MonotonicTimeNs();
        if (now >= deadline) return UMX_ERR_TIMEOUT;
        const uint64_t rem = deadline - now;
        const uint64_t slice =
            (cancel && rem > 5ULL * pal::kNsPerMs) ? (5ULL * pal::kNsPerMs) : rem;
        ring_->cv_.WaitForNs(ring_->mu_, slice);
      }
    }
    return UMX_OK;
  }

  /// Copy-take next object (supports N-subscriber broadcast & competing groups).
  template <typename U = T,
            typename std::enable_if<std::is_copy_assignable<U>::value,
                                    int>::type = 0>
  umx_err TryTake(T *out, SampleMeta *meta_out = nullptr) noexcept {
    return TryTakeImpl(out, meta_out, /*move_out=*/false);
  }

  /// Move-take next object (required for move-only types like std::unique_ptr;
  /// transfers ownership out of the ring slot so only one consumer receives it).
  template <typename U = T,
            typename std::enable_if<std::is_move_assignable<U>::value,
                                    int>::type = 0>
  umx_err TryTakeMove(T *out, SampleMeta *meta_out = nullptr) noexcept {
    return TryTakeImpl(out, meta_out, /*move_out=*/true);
  }

  template <typename U = T,
            typename std::enable_if<std::is_copy_assignable<U>::value,
                                    int>::type = 0>
  umx_err Take(T *out, int64_t timeout_ns = -1, SampleMeta *meta_out = nullptr,
               const std::atomic<bool> *cancel = nullptr) noexcept {
    return TakeLoop(out, timeout_ns, meta_out, cancel, /*move_out=*/false);
  }

  template <typename U = T,
            typename std::enable_if<std::is_move_assignable<U>::value,
                                    int>::type = 0>
  umx_err TakeMove(T *out, int64_t timeout_ns = -1,
                   SampleMeta *meta_out = nullptr,
                   const std::atomic<bool> *cancel = nullptr) noexcept {
    return TakeLoop(out, timeout_ns, meta_out, cancel, /*move_out=*/true);
  }

 private:
  uint64_t &ActiveCursorLocked() noexcept {
    return (group_id_ != 0u && consumer_slot_ >= 0)
               ? ring_->consumers_[consumer_slot_].cursor
               : cursor_;
  }

  uint64_t ReadCursorLocked() const noexcept {
    return (group_id_ != 0u && consumer_slot_ >= 0)
               ? ring_->consumers_[consumer_slot_].cursor
               : cursor_;
  }

  bool HasDataLocked() const noexcept {
    if (ring_->published_count_ == 0u) return false;
    return ReadCursorLocked() < ring_->write_seq_;
  }

  umx_err TryTakeImpl(T *out, SampleMeta *meta_out, bool move_out) noexcept {
    if (!ring_ || !out) return UMX_ERR_INVALID;
    pal::LockGuard<pal::Mutex> lk(ring_->mu_);
    for (;;) {
      if (ring_->published_count_ == 0u) return UMX_ERR_EMPTY;
      uint64_t &cur = ActiveCursorLocked();
      if (cur >= ring_->write_seq_) return UMX_ERR_EMPTY;

      uint64_t desired = cur;
      if (policy_ == ConsumePolicy::kLatest) {
        const uint64_t latest = ring_->write_seq_ - 1u;
        if (latest > cur) {
          dropped_count_ += (latest - cur);
        }
        desired = latest;
      } else {
        const uint64_t oldest = (ring_->write_seq_ > ring_->capacity_)
                                    ? (ring_->write_seq_ - ring_->capacity_)
                                    : 0u;
        if (desired < oldest) {
          dropped_count_ += (oldest - desired);
          desired = oldest;
        }
      }

      auto &slot = ring_->slots_[desired & ring_->mask_];
      cur = desired + 1u;
      if (group_id_ == 0u && consumer_slot_ >= 0) {
        ring_->consumers_[consumer_slot_].cursor = cur;
      }
      if (is_strict_ && cur > ring_->floor_seq_) {
        ring_->floor_seq_ = cur;
      }

      if (!slot.occupied || slot.seq != desired || slot.moved_out) {
        continue;
      }

      if (max_age_ns_ > 0u) {
        const uint64_t now = pal::MonotonicTimeNs();
        if (now > slot.meta.published_ns &&
            (now - slot.meta.published_ns) > max_age_ns_) {
          ++expired_count_;
          slot.consumed = true;
          if (ring_->cfg_.retention == RetentionPolicy::kAtLeastOneConsumed) {
            ring_->AdvanceConsumedLocked();
          }
          continue;
        }
      }

      AssignValue(out, slot, move_out);
      slot.consumed = true;
      if (ring_->cfg_.retention == RetentionPolicy::kAtLeastOneConsumed) {
        ring_->AdvanceConsumedLocked();
      }
      if (meta_out) {
        *meta_out = slot.meta;
      }
      return UMX_OK;
    }
  }

  template <typename U = T,
            typename std::enable_if<std::is_copy_assignable<U>::value &&
                                        std::is_move_assignable<U>::value,
                                    int>::type = 0>
  static void AssignValue(T *out, typename ObjectRing<T>::Slot &slot,
                          bool move_out) noexcept {
    if (move_out) {
      *out = std::move(*slot.Ptr());
      slot.moved_out = true;
    } else {
      *out = *slot.Ptr();
    }
  }

  template <typename U = T,
            typename std::enable_if<std::is_copy_assignable<U>::value &&
                                        !std::is_move_assignable<U>::value,
                                    int>::type = 0>
  static void AssignValue(T *out, typename ObjectRing<T>::Slot &slot,
                          bool /*move_out*/) noexcept {
    *out = *slot.Ptr();
  }

  template <typename U = T,
            typename std::enable_if<!std::is_copy_assignable<U>::value &&
                                        std::is_move_assignable<U>::value,
                                    int>::type = 0>
  static void AssignValue(T *out, typename ObjectRing<T>::Slot &slot,
                          bool /*move_out*/) noexcept {
    *out = std::move(*slot.Ptr());
    slot.moved_out = true;
  }

  umx_err TakeLoop(T *out, int64_t timeout_ns, SampleMeta *meta_out,
                   const std::atomic<bool> *cancel, bool move_out) noexcept {
    if (!ring_ || !out) return UMX_ERR_INVALID;
    const bool infinite = (timeout_ns < 0);
    const uint64_t deadline =
        (timeout_ns > 0)
            ? (pal::MonotonicTimeNs() + static_cast<uint64_t>(timeout_ns))
            : 0u;
    for (;;) {
      const umx_err rc = TryTakeImpl(out, meta_out, move_out);
      if (rc != UMX_ERR_EMPTY) return rc;
      if (timeout_ns == 0) return UMX_ERR_TIMEOUT;
      int64_t rem = -1;
      if (!infinite) {
        const uint64_t now = pal::MonotonicTimeNs();
        if (now >= deadline) return UMX_ERR_TIMEOUT;
        rem = static_cast<int64_t>(deadline - now);
      }
      const umx_err wrc = WaitForData(rem, cancel);
      if (wrc != UMX_OK) return wrc;
    }
  }

  ObjectRing<T> *ring_{nullptr};
  ConsumePolicy policy_{ConsumePolicy::kSequential};
  uint32_t group_id_{0u};
  bool is_strict_{false};
  uint64_t cursor_{0u};
  uint64_t dropped_count_{0u};
  uint64_t max_age_ns_{0u};
  uint64_t expired_count_{0u};
  int8_t consumer_slot_{-1};
};

}  // namespace umx
