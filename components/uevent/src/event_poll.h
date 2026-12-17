//
// Copyright (c) 2025 shawnfeng. All rights reserved.
//
#pragma once

#include <uevent/uevent_source.h>

#include <atomic>
#include <cstddef>
#include <cstdint>

#include "uevent_base/mutex.h"
#include "uevent_base/condition_variable.h"

#if defined(__SANITIZE_THREAD__)
#define UEVENT_TSAN_ENABLED 1
#elif defined(__has_feature)
#if __has_feature(thread_sanitizer)
#define UEVENT_TSAN_ENABLED 1
#else
#define UEVENT_TSAN_ENABLED 0
#endif
#else
#define UEVENT_TSAN_ENABLED 0
#endif

namespace uevent {

class EventPoll {
 public:
  EventPoll() = default;

  ~EventPoll() {
    for (;;) {
      EventSource *s = nullptr;
      {
        base::LockGuard<base::Mutex> lk(mu_);
        s = sources_head_ ? sources_head_ : deadline_head_;
        if (!s) {
          ready_head_ = nullptr;
          ready_tail_ = nullptr;
          deadline_head_ = nullptr;
          deadline_tail_ = nullptr;
          ready_count_ = 0;
          deadline_count_ = 0;
          timeout_fired_count_ = 0;
          break;
        }
        UnlinkSource(s);
        RemoveReadyLocked(s);
        ClearTimeoutStateLocked(s);
      }
      s->RemoveWakeup();
      // Re-check under mu_ in case a racing notify_waiters() enqueued `s`
      // before RemoveWakeup() cleared wakeup_.
      {
        base::LockGuard<base::Mutex> lk(mu_);
        RemoveReadyLocked(s);
      }
    }
  }

  EventPoll(const EventPoll &) = delete;
  EventPoll &operator=(const EventPoll &) = delete;

  uevent_err Add(EventSource &source, int timeout_ms = 0) {
    return Add(source, timeout_ms, source.user_data());
  }

  uevent_err Add(EventSource &source, int timeout_ms, uevent_data_t data) {
    if (source.HasWakeup(this)) {
      base::LockGuard<base::Mutex> lk(mu_);
      source.set_user_data(data);
      return UEVENT_OK;
    }
    if (source.HasWakeup()) {
      return UEVENT_ERR_BUSY;
    }
    const uevent_err wakeup_err = source.SetWakeup(this);
    if (wakeup_err != UEVENT_OK) return wakeup_err;

    bool needs_notify = false;
    {
      base::LockGuard<base::Mutex> lk(mu_);
      source.set_user_data(data);
      const uint32_t effective_timeout_ms =
          (timeout_ms > 0) ? static_cast<uint32_t>(timeout_ms) : source.timer_period_ms();
      if (effective_timeout_ms > 0) {
        source.deadline_ns_ = cv_.add_ms_ns(cv_.now_ns(), effective_timeout_ms);
        if ((source.poll_flags_ & EventSource::kFlagHasDeadline) == 0u) {
          source.poll_flags_ |= EventSource::kFlagHasDeadline;
          ++deadline_count_;
        }
        LinkSource(&source, true);
        deadlines_changed_ = true;
        if (waiters_ > 0 && (!signaled_ || waiters_ > 1)) {
          signaled_ = true;
          needs_notify = true;
        }
      } else {
        LinkSource(&source, false);
      }
      if (source.is_ready() && !source.in_ready_queue()) {
        EnqueueReadyLocked(&source);
        if (waiters_ > 0 && (!signaled_ || waiters_ > 1)) {
          signaled_ = true;
          needs_notify = true;
        }
      }
    }
    if (needs_notify) {
      cv_.notify_one();
    }
    return UEVENT_OK;
  }

  uevent_err Remove(EventSource &source) {
    if (!source.HasWakeup(this)) {
      return source.HasWakeup() ? UEVENT_ERR_BUSY : UEVENT_ERR_INVALID;
    }
    {
      base::LockGuard<base::Mutex> lk(mu_);
      UnlinkSource(&source);
      RemoveReadyLocked(&source);
      ClearTimeoutStateLocked(&source);
    }
    source.ClearWakeup();
    {
      base::LockGuard<base::Mutex> lk(mu_);
      RemoveReadyLocked(&source);
    }
    source.OnRemoved();
    return UEVENT_OK;
  }

  int Wait(EventSource *ready[], int max_ready, const int timeout_ms) {
    if (!ready || max_ready <= 0) {
      return UEVENT_ERR_INVALID;
    }
    return WaitImpl(max_ready, timeout_ms, [ready](int idx, EventSource *s) {
      ready[idx] = s;
    });
  }

  // Copies both the source handle and user_data while mu_ is held, preventing
  // use-after-free if another thread removes and destroys the EventSource
  // immediately after Wait() releases mu_.
  int WaitSources(uevent_source_t *ready, int max_ready, const int timeout_ms) {
    if (!ready || max_ready <= 0) {
      return UEVENT_ERR_INVALID;
    }
    return WaitImpl(max_ready, timeout_ms, [ready](int idx, EventSource *s) {
      ready[idx]._handle = s;
      ready[idx].data = s->user_data();
    });
  }

  void Stop() {
    bool should_notify = false;
    {
      base::LockGuard<base::Mutex> lk(mu_);
      stop_ = true;
      if (waiters_ > 0) {
        signaled_ = true;
        should_notify = true;
      }
    }
    if (should_notify) {
      cv_.notify_all();
    }
  }

  void NotifyReady(EventSource *source) {
    bool needs_notify = false;
    {
      base::LockGuard<base::Mutex> lk(mu_);
      if (!source->in_ready_queue()) {
        EnqueueReadyLocked(source);
        if (waiters_ > 0 && (!signaled_ || waiters_ > 1)) {
          signaled_ = true;
          needs_notify = true;
        }
      }
    }
    if (needs_notify) {
      cv_.notify_one();
    }
  }

 private:
  template <typename EmitFn>
  int WaitImpl(int max_ready, const int timeout_ms, EmitFn &&emit) {
    base::UniqueLock<base::Mutex> lk(mu_);
    if (stop_) {
      stop_ = false;
      return UEVENT_ERR_CANCELED;
    }

    bool has_loop_deadline = false;
    uint64_t loop_deadline_ns = 0u;

    for (;;) {
      uint64_t now = 0u;
      bool have_now = false;

      // Expire per-event deadlines (avoid clock_gettime when none exist; scan only deadline_head_).
      if (deadline_count_ > 0) {
        now = cv_.now_ns();
        have_now = true;
        for (EventSource *s = deadline_head_; s != nullptr; s = s->poll_next_) {
          if ((s->poll_flags_ & EventSource::kFlagHasDeadline) != 0u && now >= s->deadline_ns_) {
            s->poll_flags_ &= static_cast<uint8_t>(~EventSource::kFlagHasDeadline);
            --deadline_count_;
            if ((s->poll_flags_ & EventSource::kFlagTimeoutFired) == 0u) {
              s->poll_flags_ |= EventSource::kFlagTimeoutFired;
              ++timeout_fired_count_;
            }
            // Automatically re-arm periodic timer sources (catch up if stalled to avoid storms).
            const uint32_t period_ms = s->timer_period_ms();
            if (s->timer_periodic() && period_ms > 0) {
              uint64_t next_dl = cv_.add_ms_ns(s->deadline_ns_, period_ms);
              if (now >= next_dl) {
                next_dl = cv_.add_ms_ns(now, period_ms);
              }
              s->deadline_ns_ = next_dl;
              s->poll_flags_ |= EventSource::kFlagHasDeadline;
              ++deadline_count_;
            }
          }
        }
      }

      // Collect ready sources.
      int count = 0;
      if (timeout_fired_count_ > 0) {
        for (EventSource *s = deadline_head_;
             s != nullptr && count < max_ready && timeout_fired_count_ > 0;) {
          EventSource *next = s->poll_next_;
          if ((s->poll_flags_ & EventSource::kFlagTimeoutFired) != 0u) {
            s->poll_flags_ &= static_cast<uint8_t>(~EventSource::kFlagTimeoutFired);
            --timeout_fired_count_;
            emit(count++, s);
            RemoveReadyLocked(s);
            if ((s->poll_flags_ & EventSource::kFlagHasDeadline) == 0u) {
              MoveToPlainListLocked(s);
            }
          }
          s = next;
        }
      }

      while (ready_head_ != nullptr && count < max_ready) {
        auto *s = DequeueReadyLocked();
#if !UEVENT_TSAN_ENABLED
        // Dekker fence: pairs with notify_waiters() fence before in_ready_queue_ load.
        // Under UEVENT_TSAN_ENABLED, DequeueReadyLocked() performs a seq_cst store.
        std::atomic_thread_fence(std::memory_order_seq_cst);
#endif
        if (s->is_ready()) {
          emit(count++, s);
        } else {
          // Ensure an edge-triggered source that experienced a spurious wakeup
          // (or had data consumed elsewhere) is re-armed while mu_ is held so
          // sibling active sources do not starve it.
          s->Rearm();
          if (s->is_ready()) {
            emit(count++, s);
          }
        }
      }

      // Level-triggered fallback scan when nothing collected and ready queue is empty.
      // Collect directly via emit() to avoid double is_ready() calls and queue churn.
      if (count == 0 && ready_head_ == nullptr) {
        auto scan_list = [&](EventSource *head) {
          for (EventSource *s = head; s != nullptr; s = s->poll_next_) {
            s->Rearm();
            if (s->is_ready()) {
              if (count < max_ready) {
                emit(count++, s);
              } else {
                EnqueueReadyLocked(s);
              }
            }
          }
        };
        scan_list(sources_head_);
        scan_list(deadline_head_);
      }

      if (count > 0) {
        return count;
      }
      if (stop_) {
        stop_ = false;
        return -1;
      }
      if (timeout_ms == 0) {
        return 0;
      }

      // Lazily compute loop_deadline_ns only when we actually need to wait.
      if (timeout_ms > 0) {
        if (!have_now) {
          now = cv_.now_ns();
          have_now = true;
        }
        if (!has_loop_deadline) {
          loop_deadline_ns = cv_.add_ms_ns(now, static_cast<uint32_t>(timeout_ms));
          has_loop_deadline = true;
        } else if (now >= loop_deadline_ns) {
          return 0;
        }
      }

      // Compute earliest wake time: min(loop deadline, earliest per-event deadline).
      bool has_wake_time = has_loop_deadline;
      uint64_t wake_ns = has_loop_deadline ? loop_deadline_ns : 0u;
      if (deadline_count_ > 0) {
        for (EventSource *s = deadline_head_; s != nullptr; s = s->poll_next_) {
          if ((s->poll_flags_ & EventSource::kFlagHasDeadline) != 0u &&
              (!has_wake_time || s->deadline_ns_ < wake_ns)) {
            wake_ns = s->deadline_ns_;
            has_wake_time = true;
          }
        }
      }

      auto wake_pred = [this] {
        return ready_count_ > 0 || timeout_fired_count_ > 0 || deadlines_changed_ || stop_;
      };

      deadlines_changed_ = false;
      if (!has_wake_time) {
        // Block forever until notified.
        ++waiters_;
        signaled_ = false;
        cv_.wait(mu_, wake_pred);
        --waiters_;
      } else {
        // Wait until the earliest deadline.
        if (have_now && now >= wake_ns) {
          continue;
        }
        ++waiters_;
        signaled_ = false;
        cv_.wait_until_ns(mu_, wake_ns, wake_pred);
        --waiters_;
      }

      if (stop_) {
        stop_ = false;
        return -1;
      }
    }
  }

  void LinkSource(EventSource *s, bool in_deadline_list) {
    if ((s->poll_flags_ & EventSource::kFlagInPollList) != 0u) return;
    EventSource *&head = in_deadline_list ? deadline_head_ : sources_head_;
    EventSource *&tail = in_deadline_list ? deadline_tail_ : sources_tail_;
    s->poll_prev_ = tail;
    s->poll_next_ = nullptr;
    if (tail) {
      tail->poll_next_ = s;
    } else {
      head = s;
    }
    tail = s;
    s->poll_flags_ |= EventSource::kFlagInPollList;
    if (in_deadline_list) {
      s->poll_flags_ |= EventSource::kFlagInDeadlineList;
    }
    ++source_count_;
  }

  void UnlinkSource(EventSource *s) {
    if ((s->poll_flags_ & EventSource::kFlagInPollList) == 0u) return;
    const bool in_deadline_list = (s->poll_flags_ & EventSource::kFlagInDeadlineList) != 0u;
    EventSource *&head = in_deadline_list ? deadline_head_ : sources_head_;
    EventSource *&tail = in_deadline_list ? deadline_tail_ : sources_tail_;
    if (s->poll_prev_) {
      s->poll_prev_->poll_next_ = s->poll_next_;
    } else {
      head = s->poll_next_;
    }
    if (s->poll_next_) {
      s->poll_next_->poll_prev_ = s->poll_prev_;
    } else {
      tail = s->poll_prev_;
    }
    s->poll_prev_ = nullptr;
    s->poll_next_ = nullptr;
    s->poll_flags_ &= static_cast<uint8_t>(
        ~(EventSource::kFlagInPollList | EventSource::kFlagInDeadlineList));
    --source_count_;
  }

  void MoveToPlainListLocked(EventSource *s) {
    if ((s->poll_flags_ & EventSource::kFlagInDeadlineList) == 0u) return;
    if (s->poll_prev_) {
      s->poll_prev_->poll_next_ = s->poll_next_;
    } else {
      deadline_head_ = s->poll_next_;
    }
    if (s->poll_next_) {
      s->poll_next_->poll_prev_ = s->poll_prev_;
    } else {
      deadline_tail_ = s->poll_prev_;
    }
    s->poll_prev_ = sources_tail_;
    s->poll_next_ = nullptr;
    if (sources_tail_) {
      sources_tail_->poll_next_ = s;
    } else {
      sources_head_ = s;
    }
    sources_tail_ = s;
    s->poll_flags_ &= static_cast<uint8_t>(~EventSource::kFlagInDeadlineList);
  }

  void EnqueueReadyLocked(EventSource *s) {
    if (s->in_ready_queue()) return;
    s->ready_prev_ = ready_tail_;
    s->ready_next_ = nullptr;
    if (ready_tail_) {
      ready_tail_->ready_next_ = s;
    } else {
      ready_head_ = s;
    }
    ready_tail_ = s;
    s->set_in_ready_queue(true);
    ++ready_count_;
  }

  EventSource *DequeueReadyLocked() {
    EventSource *s = ready_head_;
    if (!s) return nullptr;
    ready_head_ = s->ready_next_;
    if (ready_head_) {
      ready_head_->ready_prev_ = nullptr;
    } else {
      ready_tail_ = nullptr;
    }
    s->ready_prev_ = nullptr;
    s->ready_next_ = nullptr;
#if UEVENT_TSAN_ENABLED
    s->clear_in_ready_queue_seq_cst();
#else
    s->set_in_ready_queue(false);
#endif
    if (ready_count_ > 0) --ready_count_;
    return s;
  }

  void RemoveReadyLocked(EventSource *s) {
    if (!s->in_ready_queue()) return;
    if (s->ready_prev_) {
      s->ready_prev_->ready_next_ = s->ready_next_;
    } else {
      ready_head_ = s->ready_next_;
    }
    if (s->ready_next_) {
      s->ready_next_->ready_prev_ = s->ready_prev_;
    } else {
      ready_tail_ = s->ready_prev_;
    }
    s->ready_prev_ = nullptr;
    s->ready_next_ = nullptr;
    s->set_in_ready_queue(false);
    if (ready_count_ > 0) --ready_count_;
  }

  void ClearTimeoutStateLocked(EventSource *s) {
    if ((s->poll_flags_ & EventSource::kFlagHasDeadline) != 0u) {
      s->poll_flags_ &= static_cast<uint8_t>(~EventSource::kFlagHasDeadline);
      if (deadline_count_ > 0) --deadline_count_;
    }
    if ((s->poll_flags_ & EventSource::kFlagTimeoutFired) != 0u) {
      s->poll_flags_ &= static_cast<uint8_t>(~EventSource::kFlagTimeoutFired);
      if (timeout_fired_count_ > 0) --timeout_fired_count_;
    }
  }

  base::Mutex mu_;
  base::ConditionVariable cv_;
  EventSource *sources_head_{nullptr};
  EventSource *sources_tail_{nullptr};
  EventSource *deadline_head_{nullptr};
  EventSource *deadline_tail_{nullptr};
  size_t source_count_{0};
  EventSource *ready_head_{nullptr};
  EventSource *ready_tail_{nullptr};
  size_t ready_count_{0};
  size_t deadline_count_{0};
  size_t timeout_fired_count_{0};
  size_t waiters_{0};
  bool signaled_{false};
  bool deadlines_changed_{false};
  std::atomic<bool> stop_{false};
};

}  // namespace uevent

