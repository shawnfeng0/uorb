#pragma once

#include <umx_ev/umx_ev.h>
#include <umx_pal/pal.h>

#include <atomic>

namespace umx {
namespace ev {

class EventPoll;

/**
 * EventSource: internal abstract base for anything that can be polled by
 * EventPoll.
 *
 * Zero OS headers — all synchronization and timestamps delegate to umx_pal.
 */
class EventSource {
 public:
  EventSource() = default;
  virtual ~EventSource() = default;

  EventSource(const EventSource &) = delete;
  EventSource(EventSource &&) = delete;
  EventSource &operator=(const EventSource &) = delete;
  EventSource &operator=(EventSource &&) = delete;

  virtual umx_ev_err SetWakeup(EventPoll *poll) {
    if (!poll) {
      return UMX_EV_ERR_INVALID;
    }
    auto *expected = static_cast<EventPoll *>(nullptr);
    if (!wakeup_.compare_exchange_strong(expected, poll, std::memory_order_acq_rel)) {
      if (expected == poll) return UMX_EV_OK;
      return UMX_EV_ERR_BUSY;
    }
    return UMX_EV_OK;
  }

  virtual bool RemoveWakeup() {
    OnRemoved();
    ClearWakeup();
    return true;
  }

  // Clear wakeup_ under notify_mu_. Blocks until any in-flight
  // notify_waiters() call completes, then sets wakeup_ to nullptr.
  // Must be called OUTSIDE EventPoll::mu_ to preserve strict lock ordering.
  void ClearWakeup();

  virtual void OnRemoved() {}

  bool HasWakeup() const { return wakeup_.load(std::memory_order_acquire) != nullptr; }
  bool HasWakeup(const EventPoll *poll) const {
    return wakeup_.load(std::memory_order_acquire) == poll;
  }

  bool in_ready_queue() const {
    return in_ready_queue_.load(std::memory_order_relaxed);
  }
  void set_in_ready_queue(bool v) {
    in_ready_queue_.store(v, std::memory_order_release);
  }

  umx_ev_data_t user_data() const { return user_data_; }
  void set_user_data(umx_ev_data_t data) { user_data_ = data; }

  virtual bool is_ready() const = 0;

  // Optional manual-trigger hooks (zero RTTI).
  virtual bool Trigger() { return false; }
  virtual bool Reset() { return false; }

  // Optional timer hooks (zero RTTI).
  virtual uint32_t timer_period_ms() const { return 0; }
  virtual bool timer_periodic() const { return false; }

  // Borrowed EventSource views owned by an upper-layer handle (e.g. UMX
  // subscriber) return false so umx_ev_source_destroy() is a safe no-op.
  virtual bool is_owned_by_umx_ev() const { return true; }

  // Wake the EventPoll blocked in Wait(). Thread-safe.
  void notify_waiters();

 private:
  friend class EventPoll;

  umx::pal::Mutex notify_mu_{};
  std::atomic<EventPoll *> wakeup_{nullptr};
  std::atomic<bool> in_ready_queue_{false};
  umx_ev_data_t user_data_{nullptr};

  // Intrusive doubly-linked list links owned by EventPoll (guarded by EventPoll::mu_).
  EventSource *poll_prev_{nullptr};
  EventSource *poll_next_{nullptr};
  bool in_poll_list_{false};

  // Intrusive FIFO ready-queue links owned by EventPoll (guarded by EventPoll::mu_).
  EventSource *ready_prev_{nullptr};
  EventSource *ready_next_{nullptr};

  // Per-event monotonic nanosecond deadline owned by EventPoll (guarded by EventPoll::mu_).
  uint64_t deadline_ns_{0};
  bool has_deadline_{false};
  bool timeout_fired_{false};
};

}  // namespace ev
}  // namespace umx
