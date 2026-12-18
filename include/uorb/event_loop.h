/**
 * @file event_loop.h
 * Single-threaded, user-driven C++ event loop for uORB topics and timers.
 *
 * Spawns zero threads: callers drive callback dispatch on their own thread via
 * Run() or RunOnce(). For a dedicated worker thread, see <uorb/async_dispatcher.h>.
 */

#pragma once

#ifdef __cplusplus

#include <uevent/uevent.h>
#include <uorb/uorb.h>

#include <atomic>
#include <new>
#include <type_traits>
#include <utility>

namespace uorb {

namespace detail {
template <typename T, typename... Args>
inline T *New(Args &&...args) {
  void *mem = Alloc(sizeof(T));
  if (!mem) return nullptr;
#if defined(__cpp_exceptions)
  try {
    return new (mem) T(std::forward<Args>(args)...);
  } catch (...) {
    Free(mem);
    throw;
  }
#else
  return new (mem) T(std::forward<Args>(args)...);
#endif
}

template <typename T>
inline void Delete(T *ptr) {
  if (!ptr) return;
  ptr->~T();
  Free(ptr);
}
}  // namespace detail

/// Per-subscription queue consumption policy shared by EventLoop and AsyncDispatcher.
enum class ConsumePolicy : uint8_t {
  kSingle,      ///< Default: copy at most 1 sample per wakeup (fair across topics)
  kLatestOnly,  ///< Drain backlog and invoke callback once with the newest sample
  kDrainAll,    ///< Drain queued samples (bounded per turn) and invoke callback for each
};

/**
 * EventLoop: C++ wrapper around the generic event loop C API.
 * Provides type-safe callback dispatch for uORB subscriptions and timers
 * without std::function or hash map lookup overhead.
 *
 * Thread safety: Not thread-safe, except for Quit() which is thread-safe
 * and may be called from any thread. Subscribe, AddTimer, Unsubscribe,
 * RunOnce, Run, and the destructor must be called from the same thread.
 * Callbacks run on the caller's thread inside RunOnce/Run.
 */
class EventLoop {
 public:
  using Token = uint64_t;
  using ConsumePolicy = uorb::ConsumePolicy;
  static constexpr Token kInvalidToken = 0;

  EventLoop() { uevent_create(&base_); }
  ~EventLoop() {
    EntryBase *cur = entries_head_;
    entries_head_ = nullptr;
    while (cur != nullptr) {
      EntryBase *next = cur->next;
      DestroyEntry(cur);
      cur = next;
    }
    if (base_._handle) {
      uevent_destroy(&base_);
    }
  }

  EventLoop(const EventLoop &) = delete;
  EventLoop &operator=(const EventLoop &) = delete;

  explicit operator bool() const { return base_._handle != nullptr; }

  template <const orb_metadata &meta, typename Callback>
  Token Subscribe(Callback &&cb, unsigned instance = 0,
                  ConsumePolicy policy = ConsumePolicy::kSingle) {
    if (!base_._handle) return kInvalidToken;

    orb_sub_t sub = ORB_SUB_INITIALIZER;
    if (orb_sub_create_multi(&sub, &meta, instance) != ORB_OK) return kInvalidToken;

    uevent_source_t source = orb_sub_event_source(sub);
    if (!source._handle) {
      orb_sub_destroy(&sub);
      return kInvalidToken;
    }

    using MsgType = typename msg::TypeMap<meta>::type;
    using Callable = typename std::decay<Callback>::type;
    auto *entry = detail::New<TypedEntry<MsgType, Callable>>(
        sub, source, policy, std::forward<Callback>(cb));
    if (!entry) {
      orb_sub_destroy(&sub);
      return kInvalidToken;
    }

    return RegisterEntry(entry);
  }

  /// Subscribe to a variable-length byte-stream topic (defined with ORB_DEFINE_BYTES).
  /// Callback signature: void(const void *data, size_t len).
  /// max_frame_bytes == 0 defaults to (orb_meta_bytes_capacity(&meta) - 4).
  template <const orb_metadata &meta, typename Callback>
  Token SubscribeBytes(Callback &&cb, unsigned instance = 0,
                       ConsumePolicy policy = ConsumePolicy::kSingle,
                       size_t max_frame_bytes = 0) {
    if (!base_._handle || !orb_meta_is_bytes(&meta)) return kInvalidToken;

    const uint32_t ring_cap = orb_meta_bytes_capacity(&meta);
    if (ring_cap < 8u) return kInvalidToken;
    const size_t buf_cap = (max_frame_bytes > 0u) ? max_frame_bytes
                                                  : static_cast<size_t>(ring_cap - 4u);

    orb_sub_t sub = ORB_SUB_INITIALIZER;
    if (orb_sub_create_multi(&sub, &meta, instance) != ORB_OK) return kInvalidToken;

    uevent_source_t source = orb_sub_event_source(sub);
    if (!source._handle) {
      orb_sub_destroy(&sub);
      return kInvalidToken;
    }

    void *scratch = detail::Alloc(buf_cap);
    if (!scratch) {
      orb_sub_destroy(&sub);
      return kInvalidToken;
    }

    using Callable = typename std::decay<Callback>::type;
    auto *entry = detail::New<BytesEntry<Callable>>(
        sub, source, policy, scratch, buf_cap, std::forward<Callback>(cb));
    if (!entry) {
      detail::Free(scratch);
      orb_sub_destroy(&sub);
      return kInvalidToken;
    }

    return RegisterEntry(entry);
  }

  /// Member-function overload for Subscribe().
  template <const orb_metadata &meta, typename C, typename R>
  Token Subscribe(R (C::*method)(const typename msg::TypeMap<meta>::type &),
                  C *obj, unsigned instance = 0,
                  ConsumePolicy policy = ConsumePolicy::kSingle) {
    if (!obj) return kInvalidToken;
    return Subscribe<meta>(
        [obj, method](const typename msg::TypeMap<meta>::type &m) { (obj->*method)(m); },
        instance, policy);
  }

  /// Register a monotonic timer callback dispatched inside Run()/RunOnce().
  template <typename Callback>
  Token AddTimer(uint32_t period_ms, Callback &&cb, bool periodic = true) {
    if (!base_._handle || period_ms == 0) return kInvalidToken;

    uevent_source_t source = UEVENT_SOURCE_INITIALIZER;
    if (uevent_timer_source_create(&source, period_ms, periodic) != 0) {
      return kInvalidToken;
    }

    using Callable = typename std::decay<Callback>::type;
    auto *entry = detail::New<TimerEntry<Callable>>(source, std::forward<Callback>(cb));
    if (!entry) {
      uevent_source_destroy(&source);
      return kInvalidToken;
    }

    return RegisterEntry(entry);
  }

  /// Member-function overload for AddTimer().
  template <typename C, typename R>
  Token AddTimer(uint32_t period_ms, R (C::*method)(), C *obj, bool periodic = true) {
    if (!obj) return kInvalidToken;
    return AddTimer(period_ms, [obj, method]() { (obj->*method)(); }, periodic);
  }

  /// Unsubscribe a topic or cancel a timer by token. Safe to call from inside a callback.
  bool Unsubscribe(Token token) {
    if (token == kInvalidToken) return false;
    EntryBase *entry = UnlinkEntry(token);
    if (!entry) return false;
    if (entry->in_callback) {
      entry->pending_destroy = true;
      return true;
    }
    DestroyEntry(entry);
    return true;
  }

  int RunOnce(int timeout_ms = -1) {
    if (!base_._handle || quit_requested_.load()) return -1;

    uevent_source_t ready[32];
    int n = uevent_loop(&base_, ready, 32, timeout_ms);
    if (n <= 0) return n;

    for (int i = 0; i < n; ++i) {
      EntryBase *entry = FindEntry(ready[i].data.u64);
      if (!entry) continue;
      entry->in_callback = true;
      entry->Dispatch(quit_requested_);
      entry->in_callback = false;
      if (entry->pending_destroy) {
        DestroyEntry(entry);
      }
    }
    return n;
  }

  /// Run the loop until Quit() is requested or an error occurs.
  /// Returns true if the loop exited because of Quit(), false on error
  /// or if it was invoked on an invalid / empty EventLoop.
  /// Note: Run() returns false immediately if there are no subscriptions.
  /// Callers should add subscriptions via Subscribe() before calling Run().
  /// Run() resets quit_requested_ at the start, so it can be called again
  /// after a previous Quit(). Calling Quit() before Run() has no effect —
  /// the flag is cleared when Run() starts.
  bool Run() {
    quit_requested_.store(false);
    while (!quit_requested_.load()) {
      if (entries_head_ == nullptr) {
        return false;
      }
      int n = RunOnce(-1);
      if (n < 0) {
        return quit_requested_.load();
      }
    }
    return true;
  }

  void Quit() {
    quit_requested_.store(true);
    if (base_._handle) uevent_loopbreak(&base_);
  }

 private:
  static constexpr uint32_t kMaxDrainIterations = 64u;

  struct EntryBase {
    EntryBase(orb_sub_t s, uevent_source_t src, ConsumePolicy p)
        : sub(s), source(src), policy(p) {}
    virtual ~EntryBase() = default;
    virtual void Dispatch(const std::atomic<bool> &quit_requested) = 0;

    orb_sub_t sub;
    uevent_source_t source;
    Token token{kInvalidToken};
    EntryBase *next{nullptr};
    ConsumePolicy policy{ConsumePolicy::kSingle};
    bool in_callback{false};
    bool pending_destroy{false};
  };

  template <typename MsgType, typename Callable>
  struct TypedEntry final : EntryBase {
    template <typename G>
    TypedEntry(orb_sub_t s, uevent_source_t src, ConsumePolicy p, G &&g)
        : EntryBase(s, src, p), cb(std::forward<G>(g)) {}

    void Dispatch(const std::atomic<bool> &quit_requested) override {
      switch (policy) {
        case ConsumePolicy::kSingle: {
          if (orb_sub_check_update(sub)) {
            MsgType msg;
            if (orb_sub_copy(sub, &msg) == ORB_OK) {
              cb(msg);
            }
          }
          break;
        }
        case ConsumePolicy::kLatestOnly: {
          MsgType msg;
          bool has_msg = false;
          for (uint32_t i = 0; i < kMaxDrainIterations && orb_sub_check_update(sub); ++i) {
            if (orb_sub_copy(sub, &msg) == ORB_OK) {
              has_msg = true;
            } else {
              break;
            }
          }
          if (has_msg) {
            cb(msg);
          }
          break;
        }
        case ConsumePolicy::kDrainAll: {
          for (uint32_t i = 0; i < kMaxDrainIterations && orb_sub_check_update(sub); ++i) {
            MsgType msg;
            if (orb_sub_copy(sub, &msg) != ORB_OK) {
              break;
            }
            cb(msg);
            if (quit_requested.load(std::memory_order_acquire) || pending_destroy) {
              break;
            }
          }
          break;
        }
      }
    }

    Callable cb;
  };

  template <typename Callable>
  struct BytesEntry final : EntryBase {
    template <typename G>
    BytesEntry(orb_sub_t s, uevent_source_t src, ConsumePolicy p, void *buf, size_t cap, G &&g)
        : EntryBase(s, src, p), scratch(buf), scratch_cap(cap), cb(std::forward<G>(g)) {}

    ~BytesEntry() override {
      if (scratch) {
        detail::Free(scratch);
        scratch = nullptr;
      }
    }

    void Dispatch(const std::atomic<bool> &quit_requested) override {
      switch (policy) {
        case ConsumePolicy::kSingle: {
          if (orb_sub_check_update(sub)) {
            size_t len = 0u;
            if (orb_sub_copy_bytes(sub, scratch, scratch_cap, &len) == ORB_OK) {
              cb(static_cast<const void *>(scratch), len);
            }
          }
          break;
        }
        case ConsumePolicy::kLatestOnly: {
          size_t len = 0u;
          bool has_msg = false;
          for (uint32_t i = 0; i < kMaxDrainIterations && orb_sub_check_update(sub); ++i) {
            size_t cur_len = 0u;
            if (orb_sub_copy_bytes(sub, scratch, scratch_cap, &cur_len) == ORB_OK) {
              len = cur_len;
              has_msg = true;
            } else {
              break;
            }
          }
          if (has_msg) {
            cb(static_cast<const void *>(scratch), len);
          }
          break;
        }
        case ConsumePolicy::kDrainAll: {
          for (uint32_t i = 0; i < kMaxDrainIterations && orb_sub_check_update(sub); ++i) {
            size_t len = 0u;
            if (orb_sub_copy_bytes(sub, scratch, scratch_cap, &len) != ORB_OK) {
              break;
            }
            cb(static_cast<const void *>(scratch), len);
            if (quit_requested.load(std::memory_order_acquire) || pending_destroy) {
              break;
            }
          }
          break;
        }
      }
    }

    void *scratch{nullptr};
    size_t scratch_cap{0};
    Callable cb;
  };

  template <typename Callable>
  struct TimerEntry final : EntryBase {
    template <typename G>
    TimerEntry(uevent_source_t src, G &&g)
        : EntryBase(ORB_SUB_INITIALIZER, src, ConsumePolicy::kSingle),
          cb(std::forward<G>(g)) {}

    void Dispatch(const std::atomic<bool> &) override { cb(); }

    Callable cb;
  };

  Token RegisterEntry(EntryBase *entry) {
    Token tok = ++next_token_;
    if (tok == kInvalidToken) {
      tok = ++next_token_;
    }
    entry->token = tok;
    entry->source.data.u64 = tok;
    if (uevent_add(&base_, &entry->source, 0) != 0) {
      if (entry->sub._handle) {
        orb_sub_destroy(&entry->sub);
      } else {
        uevent_source_destroy(&entry->source);
      }
      detail::Delete(entry);
      return kInvalidToken;
    }
    entry->next = entries_head_;
    entries_head_ = entry;
    return tok;
  }

  EntryBase *FindEntry(Token token) const {
    for (EntryBase *cur = entries_head_; cur != nullptr; cur = cur->next) {
      if (cur->token == token) return cur;
    }
    return nullptr;
  }

  EntryBase *UnlinkEntry(Token token) {
    EntryBase **pp = &entries_head_;
    while (*pp != nullptr) {
      if ((*pp)->token == token) {
        EntryBase *found = *pp;
        *pp = found->next;
        found->next = nullptr;
        return found;
      }
      pp = &((*pp)->next);
    }
    return nullptr;
  }

  void DestroyEntry(EntryBase *entry) {
    if (base_._handle) {
      uevent_remove(&base_, &entry->source);
    }
    if (entry->sub._handle) {
      orb_sub_destroy(&entry->sub);
    } else {
      uevent_source_destroy(&entry->source);
    }
    detail::Delete(entry);
  }

  uevent_t base_ = UEVENT_INITIALIZER;
  EntryBase *entries_head_{nullptr};
  Token next_token_{0};
  std::atomic<bool> quit_requested_{false};
};

}  // namespace uorb

#endif  // __cplusplus
