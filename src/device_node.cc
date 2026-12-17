#include "device_node.h"

#include <pthread.h>

#include <cstring>
#include <new>
#include <type_traits>

#include "base/allocator.h"
#include "base/mutex.h"

static_assert(sizeof(std::atomic<uint32_t>) == sizeof(uint32_t),
              "uorb requires 4-byte lock-free std::atomic<uint32_t>");
static_assert(alignof(std::atomic<uint32_t>) == alignof(uint32_t),
              "uorb requires 4-byte aligned std::atomic<uint32_t>");
static_assert(std::is_trivially_destructible<std::atomic<uint32_t>>::value,
              "atomic<uint32_t> must be trivially destructible");
static_assert(sizeof(unsigned) == sizeof(uint32_t),
              "unsigned generation parameter must be 32-bit");

#if defined(__SANITIZE_THREAD__)
#define UORB_TSAN_ENABLED 1
#elif defined(__has_feature)
#if __has_feature(thread_sanitizer)
#define UORB_TSAN_ENABLED 1
#else
#define UORB_TSAN_ENABLED 0
#endif
#else
#define UORB_TSAN_ENABLED 0
#endif

#ifndef UORB_WAIT_STRIPES
#if UINTPTR_MAX <= 0xFFFFFFFFu
#define UORB_WAIT_STRIPES 1u
#else
#define UORB_WAIT_STRIPES 4u
#endif
#endif

namespace {

pthread_once_t g_global_locks_once = PTHREAD_ONCE_INIT;
pthread_mutex_t g_wait_stripes[UORB_WAIT_STRIPES];
pthread_mutex_t g_alloc_lock;

void InitGlobalLocks() {
  for (size_t i = 0u; i < UORB_WAIT_STRIPES; ++i) {
    uorb::base::InitMutexPI(&g_wait_stripes[i]);
  }
  uorb::base::InitMutexPI(&g_alloc_lock);
}

size_t WaitStripeIdx(const uorb::DeviceNode *node) {
  return (UORB_WAIT_STRIPES <= 1u)
             ? 0u
             : ((reinterpret_cast<uintptr_t>(node) >> 4u) % UORB_WAIT_STRIPES);
}

void WaitStripeLock(const uorb::DeviceNode *node) {
  (void)pthread_once(&g_global_locks_once, InitGlobalLocks);
  pthread_mutex_lock(&g_wait_stripes[WaitStripeIdx(node)]);
}

void WaitStripeUnlock(const uorb::DeviceNode *node) {
  pthread_mutex_unlock(&g_wait_stripes[WaitStripeIdx(node)]);
}

void AllocLock() {
  (void)pthread_once(&g_global_locks_once, InitGlobalLocks);
  pthread_mutex_lock(&g_alloc_lock);
}

void AllocUnlock() {
  pthread_mutex_unlock(&g_alloc_lock);
}

inline uint16_t NormalizeQueueSize(uint16_t q) {
  return (q == 0u) ? 1u : q;
}

inline bool IsPowerOfTwo(uint32_t v) {
  return (v != 0u) && ((v & (v - 1u)) == 0u);
}

inline uint32_t ComputeGenMod(uint16_t raw_q) {
  const uint32_t q = NormalizeQueueSize(raw_q);
  return (q == 1u || IsPowerOfTwo(q)) ? 0u : ((0x7FFFFFFFu / q) * q);
}

inline void WritePayload(uint8_t *dst, const void *src, size_t byte_size) {
#if UORB_TSAN_ENABLED
  auto *dst_words = reinterpret_cast<std::atomic<uint32_t> *>(dst);
  const auto *bytes = static_cast<const uint8_t *>(src);
  const size_t full_words = byte_size / sizeof(uint32_t);
  for (size_t i = 0; i < full_words; ++i) {
    uint32_t w;
    std::memcpy(&w, bytes + i * sizeof(uint32_t), sizeof(uint32_t));
    dst_words[i].store(w, std::memory_order_relaxed);
  }
  const size_t rem = byte_size % sizeof(uint32_t);
  if (rem > 0) {
    uint32_t w = 0;
    std::memcpy(&w, bytes + full_words * sizeof(uint32_t), rem);
    dst_words[full_words].store(w, std::memory_order_relaxed);
  }
#else
  if (byte_size > 0u) {
    std::memcpy(dst, src, byte_size);
  }
#endif
}

inline void ReadPayload(void *dst, const uint8_t *src, size_t byte_size) {
#if UORB_TSAN_ENABLED
  const auto *src_words = reinterpret_cast<const std::atomic<uint32_t> *>(src);
  auto *bytes = static_cast<uint8_t *>(dst);
  const size_t full_words = byte_size / sizeof(uint32_t);
  for (size_t i = 0; i < full_words; ++i) {
    const uint32_t w = src_words[i].load(std::memory_order_relaxed);
    std::memcpy(bytes + i * sizeof(uint32_t), &w, sizeof(uint32_t));
  }
  const size_t rem = byte_size % sizeof(uint32_t);
  if (rem > 0) {
    const uint32_t w = src_words[full_words].load(std::memory_order_relaxed);
    std::memcpy(bytes + full_words * sizeof(uint32_t), &w, rem);
  }
#else
  if (byte_size > 0u) {
    std::memcpy(dst, src, byte_size);
  }
#endif
}

inline uint32_t SeqlockReadBarrier(const std::atomic<uint32_t> &a) {
#if UORB_TSAN_ENABLED
  return a.load(std::memory_order_seq_cst);
#else
  std::atomic_thread_fence(std::memory_order_acquire);
  return a.load(std::memory_order_relaxed);
#endif
}

}  // namespace

uorb::DeviceNode::DeviceNode(const struct orb_metadata &meta, uint8_t instance)
    : meta_(meta),
      gen_mod_(ComputeGenMod(meta.o_queue_size)),
      item_size_(meta.o_size),
      queue_size_(NormalizeQueueSize(meta.o_queue_size)),
      instance_(instance) {}

uorb::DeviceNode::~DeviceNode() {
  base::Allocator::Free(buffer_.load(std::memory_order_relaxed));
  base::Allocator::Free(loan_buffer_.load(std::memory_order_relaxed));
}

void uorb::DeviceNode::StoreLastPublishTime(uint64_t ts) {
#if UINTPTR_MAX > 0xFFFFFFFFu
  last_publish_time_us_.store(ts, std::memory_order_release);
#else
  const uint32_t seq = last_pub_time_seq_.load(std::memory_order_relaxed);
  last_pub_time_seq_.store(seq + 1u, std::memory_order_relaxed);
  std::atomic_thread_fence(std::memory_order_release);
  last_pub_time_lo_.store(static_cast<uint32_t>(ts), std::memory_order_relaxed);
  last_pub_time_hi_.store(static_cast<uint32_t>(ts >> 32u), std::memory_order_relaxed);
  last_pub_time_seq_.store(seq + 2u, std::memory_order_release);
#endif
}

uint64_t uorb::DeviceNode::LoadLastPublishTime() const {
#if UINTPTR_MAX > 0xFFFFFFFFu
  return last_publish_time_us_.load(std::memory_order_acquire);
#else
  for (;;) {
    const uint32_t s1 = last_pub_time_seq_.load(std::memory_order_acquire);
    if ((s1 & 1u) != 0u) {
      continue;
    }
    const uint32_t lo = last_pub_time_lo_.load(std::memory_order_relaxed);
    const uint32_t hi = last_pub_time_hi_.load(std::memory_order_relaxed);
    std::atomic_thread_fence(std::memory_order_acquire);
    const uint32_t s2 = last_pub_time_seq_.load(std::memory_order_relaxed);
    if (s1 == s2) {
      return (static_cast<uint64_t>(hi) << 32u) | static_cast<uint64_t>(lo);
    }
  }
#endif
}

bool uorb::DeviceNode::Copy(void *dst, unsigned *sub_generation_ptr) const {
  if (!dst || !sub_generation_ptr) {
    return false;
  }

  const uint8_t *buf = buffer_.load(std::memory_order_acquire);
  if (!buf) {
    return false;
  }

  const size_t stride = slot_stride();

  if (is_state_pp()) {
    for (;;) {
      const uint32_t c1 = ctrl_.load(std::memory_order_acquire);
      const uint32_t gen1 = c1 >> kStateGenShift;
      if (gen1 == 0u) {
        return false;
      }
      const uint32_t idx = c1 & kStateActiveMask;
      ReadPayload(dst, buf + static_cast<size_t>(idx) * stride, item_size_);
      const uint32_t c2 = SeqlockReadBarrier(ctrl_);
      if ((c2 >> kStateGenShift) == gen1) {
        *sub_generation_ptr = gen1;
        return true;
      }
    }
  }

  for (;;) {
    const uint32_t ctrl1 = ctrl_.load(std::memory_order_acquire);
    const uint32_t c1 = ctrl1 >> kQueueGenShift;
    if (c1 == 0u && (state_flags_.load(std::memory_order_acquire) & kFlagPublished) == 0u) {
      return false;
    }
    const uint32_t w1 = ((ctrl1 & kQueueWritingBit) != 0u) ? GenInc(c1) : c1;

    // For queue_size == N and commit_gen == c1, committed slots span [c1 - N, c1 - 1] mod gen_mod_.
    uint32_t desired_gen = *sub_generation_ptr;
    const uint32_t dist_c = GenDist(c1, desired_gen);
    if (dist_c == 0u) {
      desired_gen = GenSub(c1, 1u);
    } else if (dist_c > queue_size_) {
      desired_gen = GenSub(c1, queue_size_);
    }

    // Single-core RTOS preemption skip: if the oldest slot is currently mid-write
    // (w1 advanced past desired_gen + queue_size_), jump straight to the next clean slot.
    if (GenDist(w1, desired_gen) > queue_size_) {
      desired_gen = GenSub(w1, queue_size_);
    }

    const size_t slot = GenSlot(desired_gen);
    ReadPayload(dst, buf + slot * stride, item_size_);

    const uint32_t ctrl2 = SeqlockReadBarrier(ctrl_);
    const uint32_t c2 = ctrl2 >> kQueueGenShift;
    const uint32_t w2 = ((ctrl2 & kQueueWritingBit) != 0u) ? GenInc(c2) : c2;
    const uint32_t dist_w2 = GenDist(w2, desired_gen);
    if (dist_w2 == 0u || dist_w2 > queue_size_) {
      continue;
    }

    *sub_generation_ptr = GenInc(desired_gen);
    return true;
  }
}

unsigned uorb::DeviceNode::updates_available(unsigned generation) const {
  if (is_state_pp()) {
    const uint32_t cur_gen = ctrl_.load(std::memory_order_seq_cst) >> kStateGenShift;
    return (cur_gen != 0u && cur_gen != generation) ? 1u : 0u;
  }
  return GenDist(ctrl_.load(std::memory_order_seq_cst) >> kQueueGenShift, generation);
}

bool uorb::DeviceNode::EnsureBuffer() {
  if (buffer_.load(std::memory_order_acquire) != nullptr) {
    return true;
  }

  AllocLock();
  uint8_t *buf = buffer_.load(std::memory_order_relaxed);
  if (buf != nullptr) {
    AllocUnlock();
    return true;
  }

  const size_t total_bytes = static_cast<size_t>(physical_slots()) * slot_stride();
  void *raw = base::Allocator::Alloc(total_bytes);
  if (nullptr == raw) {
    AllocUnlock();
    return false;
  }

  buf = static_cast<uint8_t *>(raw);
#if UORB_TSAN_ENABLED
  auto *payload_init = reinterpret_cast<std::atomic<uint32_t> *>(buf);
  const size_t total_words = total_bytes / sizeof(uint32_t);
  for (size_t i = 0; i < total_words; ++i) {
    new (payload_init + i) std::atomic<uint32_t>(0);
  }
#else
  std::memset(buf, 0, total_bytes);
#endif

  buffer_.store(buf, std::memory_order_release);
  AllocUnlock();
  return true;
}

orb_err uorb::DeviceNode::Loan(void **out_msg) {
  if (!out_msg) {
    return ORB_ERR_INVALID;
  }
  *out_msg = nullptr;

  if (!EnsureBuffer()) {
    return ORB_ERR_NO_MEM;
  }

  uint8_t *lbuf = loan_buffer_.load(std::memory_order_acquire);
  if (!lbuf) {
    AllocLock();
    lbuf = loan_buffer_.load(std::memory_order_relaxed);
    if (!lbuf) {
      void *raw = base::Allocator::Alloc(item_size_);
      if (!raw) {
        AllocUnlock();
        return ORB_ERR_NO_MEM;
      }
      lbuf = static_cast<uint8_t *>(raw);
      loan_buffer_.store(lbuf, std::memory_order_release);
    }
    AllocUnlock();
  }

  bool expected = false;
  if (!loan_in_use_.compare_exchange_strong(expected, true, std::memory_order_acq_rel)) {
    return ORB_ERR_BUSY;
  }

  std::memset(lbuf, 0, item_size_);
  *out_msg = lbuf;
  return ORB_OK;
}

orb_err uorb::DeviceNode::PublishLoaned(void *loaned_msg) {
  uint8_t *lbuf = loan_buffer_.load(std::memory_order_acquire);
  if (!loaned_msg || loaned_msg != lbuf || !loan_in_use_.load(std::memory_order_acquire)) {
    return ORB_ERR_INVALID;
  }

  const orb_err err = Publish(lbuf);
  loan_in_use_.store(false, std::memory_order_release);
  return err;
}

void uorb::DeviceNode::DiscardLoan(void *loaned_msg) {
  uint8_t *lbuf = loan_buffer_.load(std::memory_order_acquire);
  if (loaned_msg && loaned_msg == lbuf) {
    loan_in_use_.store(false, std::memory_order_release);
  }
}

orb_err uorb::DeviceNode::Publish(const void *data) {
  if (data == nullptr) {
    return ORB_ERR_INVALID;
  }

  uint8_t *buf = buffer_.load(std::memory_order_acquire);
  if (buf == nullptr) {
    if (!EnsureBuffer()) {
      return ORB_ERR_NO_MEM;
    }
    buf = buffer_.load(std::memory_order_acquire);
  }

  const size_t stride = slot_stride();

  if (is_state_pp()) {
    uint32_t cur = ctrl_.load(std::memory_order_acquire);
    for (;;) {
      if ((cur & kStateWritingBit) != 0u) {
        return ORB_ERR_BUSY;
      }
      if (ctrl_.compare_exchange_weak(cur, cur | kStateWritingBit,
                                      std::memory_order_acq_rel,
                                      std::memory_order_relaxed)) {
        break;
      }
    }

    const uint32_t cur_gen = cur >> kStateGenShift;
    const uint32_t dst_idx = (cur_gen == 0u) ? 0u : (1u - (cur & kStateActiveMask));
    uint32_t next_gen = (cur_gen + 1u) & kStateGenMask;
    if (next_gen == 0u) {
      next_gen = 1u;
    }

    WritePayload(buf + static_cast<size_t>(dst_idx) * stride, data, item_size_);
    StoreLastPublishTime(orb_absolute_time_us());
    ctrl_.store((next_gen << kStateGenShift) | dst_idx, std::memory_order_seq_cst);
  } else {
    uint32_t cur = ctrl_.load(std::memory_order_acquire);
    for (;;) {
      if ((cur & kQueueWritingBit) != 0u) {
        return ORB_ERR_BUSY;
      }
      if (ctrl_.compare_exchange_weak(cur, cur | kQueueWritingBit,
                                      std::memory_order_acq_rel,
                                      std::memory_order_relaxed)) {
        break;
      }
    }

    const uint32_t cur_gen = cur >> kQueueGenShift;
    const size_t slot = GenSlot(cur_gen);

    WritePayload(buf + slot * stride, data, item_size_);
    StoreLastPublishTime(orb_absolute_time_us());
    ctrl_.store(GenInc(cur_gen) << kQueueGenShift, std::memory_order_seq_cst);

    // Set kFlagPublished strictly AFTER ctrl_ advances off 0 so a reader seeing
    // c1 == 0 during the very first publish never mistakes it for a wrap-around.
    if ((state_flags_.load(std::memory_order_relaxed) & kFlagPublished) == 0u) {
      state_flags_.fetch_or(kFlagPublished, std::memory_order_release);
    }
  }

  // Edge-triggered Dekker fast path: seq_cst load checks ARMED bit; when cleared
  // or no waiters exist, skips global stripe lock & list traversal completely.
  if ((waiters_head_.load(std::memory_order_seq_cst) & kWaitArmedBit) != 0u) {
    NotifyWaiters();
  }

  return ORB_OK;
}

bool uorb::DeviceNode::RegisterWaiter(detail::WaiterEntry *entry) {
  if (!entry || !entry->source) {
    return false;
  }

  WaitStripeLock(this);
  if (entry->attached != 0u) {
    WaitStripeUnlock(this);
    return true;
  }
  const uintptr_t raw = waiters_head_.load(std::memory_order_relaxed);
  auto *head = reinterpret_cast<detail::WaiterEntry *>(raw & ~kWaitArmedBit);
  entry->prev = nullptr;
  entry->next = head;
  entry->signaled.store(0u, std::memory_order_release);
  entry->attached = 1u;
  if (head != nullptr) {
    head->prev = entry;
  }
  waiters_head_.store(reinterpret_cast<uintptr_t>(entry) | kWaitArmedBit,
                      std::memory_order_seq_cst);
  WaitStripeUnlock(this);
  return true;
}

bool uorb::DeviceNode::UnregisterWaiter(detail::WaiterEntry *entry) {
  if (!entry) {
    return false;
  }

  WaitStripeLock(this);
  if (entry->attached == 0u) {
    WaitStripeUnlock(this);
    return false;
  }

  const uintptr_t raw = waiters_head_.load(std::memory_order_relaxed);
  auto *head = reinterpret_cast<detail::WaiterEntry *>(raw & ~kWaitArmedBit);
  if (entry->prev != nullptr) {
    entry->prev->next = entry->next;
  } else if (head == entry) {
    head = entry->next;
  }
  if (entry->next != nullptr) {
    entry->next->prev = entry->prev;
  }
  entry->prev = nullptr;
  entry->next = nullptr;
  entry->signaled.store(0u, std::memory_order_relaxed);
  entry->attached = 0u;

  if (head == nullptr) {
    waiters_head_.store(0u, std::memory_order_seq_cst);
  } else {
    waiters_head_.store(reinterpret_cast<uintptr_t>(head) | kWaitArmedBit,
                        std::memory_order_seq_cst);
  }
  WaitStripeUnlock(this);
  return true;
}

void uorb::DeviceNode::RearmWaiter(detail::WaiterEntry *entry) {
  if (!entry) {
    return;
  }
  entry->signaled.store(0u, std::memory_order_seq_cst);
  if ((waiters_head_.load(std::memory_order_seq_cst) & kWaitArmedBit) == 0u) {
    waiters_head_.fetch_or(kWaitArmedBit, std::memory_order_seq_cst);
  }
}

void uorb::DeviceNode::NotifyWaiters() {
  WaitStripeLock(this);
  const uintptr_t old = waiters_head_.fetch_and(~kWaitArmedBit, std::memory_order_seq_cst);
  if ((old & kWaitArmedBit) != 0u) {
    auto *head = reinterpret_cast<detail::WaiterEntry *>(old & ~kWaitArmedBit);
    for (auto *c = head; c != nullptr; c = c->next) {
      if (c->signaled.exchange(1u, std::memory_order_seq_cst) == 0u) {
        c->source->notify_waiters();
      }
    }
  }
  WaitStripeUnlock(this);
}

void uorb::DeviceNode::add_subscriber() {
  subscriber_count_.fetch_add(1, std::memory_order_relaxed);
}

void uorb::DeviceNode::remove_subscriber() {
  subscriber_count_.fetch_sub(1, std::memory_order_relaxed);
}

void uorb::DeviceNode::mark_untracked_subscriber() {
  if ((state_flags_.load(std::memory_order_relaxed) & kFlagUntrackedSub) == 0u) {
    state_flags_.fetch_or(kFlagUntrackedSub, std::memory_order_release);
  }
}

unsigned uorb::DeviceNode::initial_generation() const {
  if (is_state_pp()) {
    return (meta_.o_durability == ORB_DURABILITY_VOLATILE)
               ? (ctrl_.load(std::memory_order_acquire) >> kStateGenShift)
               : 0u;
  }

  const bool published = (state_flags_.load(std::memory_order_acquire) & kFlagPublished) != 0u;
  const unsigned gen = ctrl_.load(std::memory_order_acquire) >> kQueueGenShift;

  if (meta_.o_durability == ORB_DURABILITY_VOLATILE) {
    return gen;
  }

  // Durable topic: if there are any previous publications allow the subscriber to read the latest one
  return (published || gen != 0u) ? GenSub(gen, 1u) : 0u;
}

void uorb::DeviceNode::remove_publisher() {
  publisher_count_.fetch_sub(1, std::memory_order_release);
}

void uorb::DeviceNode::add_publisher() {
  publisher_count_.fetch_add(1, std::memory_order_release);
}

void uorb::DeviceNode::mark_untracked_publisher() {
  if ((state_flags_.load(std::memory_order_relaxed) & kFlagUntrackedPub) == 0u) {
    state_flags_.fetch_or(kFlagUntrackedPub, std::memory_order_release);
  }
}

void uorb::DeviceNode::FillStatus(orb_status *status) const {
  const uint8_t flags = state_flags_.load(std::memory_order_acquire);
  status->queue_size = queue_size_;
  status->subscriber_count = subscriber_count();
  status->has_untracked_subscriber = (flags & kFlagUntrackedSub) != 0u;
  status->publisher_count = publisher_count();
  status->has_untracked_publisher = (flags & kFlagUntrackedPub) != 0u;
  status->latest_data_index = is_state_pp()
                                  ? (ctrl_.load(std::memory_order_acquire) >> kStateGenShift)
                                  : (ctrl_.load(std::memory_order_acquire) >> kQueueGenShift);
  status->last_publish_time_us = LoadLastPublishTime();
}
