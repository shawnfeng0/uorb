#pragma once

#include <uevent/uevent.h>

#include <atomic>
#include <cstdint>

namespace uevent {

class EventPoll;

/**
 * EventSource: internal abstract base for anything that can be polled by
 * EventPoll.
 *
 * Users do not subclass this directly — use uevent_source_create() (C API)
 * to create custom event sources. This class is an internal implementation
 * detail shared by CEventSource (C callback wrapper) and EventPoll.
 */
class EventSource {
 public:
  EventSource() = default;
  virtual ~EventSource() = default;
  EventSource(const EventSource &) = delete;
  EventSource(EventSource &&) = delete;
  EventSource &operator=(const EventSource &) = delete;
  EventSource &operator=(EventSource &&) = delete;

  virtual uevent_err SetWakeup(EventPoll *poll) {
    if (!poll) {
      return UEVENT_ERR_INVALID;
    }
    auto *expected = static_cast<EventPoll *>(nullptr);
    if (!wakeup_.compare_exchange_strong(expected, poll, std::memory_order_acq_rel)) {
      if (expected == poll) return UEVENT_OK;
      return UEVENT_ERR_BUSY;
    }
    return UEVENT_OK;
  }

  virtual bool RemoveWakeup() {
    OnRemoved();
    ClearWakeup();
    return true;
  }

  // Clear wakeup_ under global striped notify lock. Blocks until any in-flight
  // notify_waiters() call completes, then sets wakeup_ to nullptr.
  // Must be called OUTSIDE EventPoll::mu_ — notify_waiters() calls
  // NotifyReady which acquires mu_, causing AB-BA deadlock if
  // called while mu_ is held.
  void ClearWakeup();

  // Called outside EventPoll::mu_ when the source is removed from an EventPoll
  // (e.g., to unregister publish callbacks without lock-ordering deadlocks).
  // Note: EventPoll::Remove() clears wakeup_ before calling OnRemoved(),
  // whereas RemoveWakeup() (used by ~EventPoll() and failed Add()) calls
  // OnRemoved() before ClearWakeup().
  virtual void OnRemoved() {}

  // Optional edge-triggered notification re-arm hook invoked by EventPoll::WaitImpl()
  // immediately before checking is_ready() when transitioning back to idle wait
  // (or after a spurious wakeup). Implementations MUST be 100% lock-free / non-blocking
  // because EventPoll::mu_ is held by the caller.
  virtual void Rearm() {}

  bool HasWakeup() const { return wakeup_.load(std::memory_order_acquire) != nullptr; }
  bool HasWakeup(const EventPoll *poll) const {
    return wakeup_.load(std::memory_order_acquire) == poll;
  }

  bool in_ready_queue() const {
    return in_ready_queue_.load(std::memory_order_relaxed) != 0u;
  }
  void set_in_ready_queue(bool v) {
    in_ready_queue_.store(v ? 1u : 0u, std::memory_order_release);
  }
  void clear_in_ready_queue_seq_cst() {
    in_ready_queue_.store(0u, std::memory_order_seq_cst);
  }

  uevent_data_t user_data() const { return user_data_; }
  void set_user_data(uevent_data_t data) { user_data_ = data; }

  virtual bool is_ready() const = 0;

  // Optional manual-trigger hooks (implemented by ManualEventSource).
  // Avoids RTTI so uevent stays compatible with -fno-rtti builds.
  virtual bool Trigger() { return false; }
  virtual bool Reset() { return false; }

  // Optional timer hooks (implemented by TimerEventSource, zero RTTI).
  virtual uint32_t timer_period_ms() const { return 0; }
  virtual bool timer_periodic() const { return false; }

  // Returns true if uevent_source_destroy() should delete this instance.
  // Borrowed EventSource views owned by another object (e.g. a uORB subscriber)
  // override this to return false so uevent_source_destroy() only clears the
  // handle without double-freeing the owner.
  virtual bool is_owned_by_uevent() const { return true; }

  // Wake the EventPoll blocked in Wait(). Call this from the event-producing
  // path (e.g., publisher thread). Thread-safe.
  void notify_waiters();

 private:
  friend class EventPoll;

  static constexpr uint8_t kFlagInPollList = 1u << 0;
  static constexpr uint8_t kFlagInDeadlineList = 1u << 1;
  static constexpr uint8_t kFlagHasDeadline = 1u << 2;
  static constexpr uint8_t kFlagTimeoutFired = 1u << 3;

  std::atomic<EventPoll *> wakeup_{nullptr};
  uevent_data_t user_data_{nullptr};

  // Intrusive doubly-linked list links owned by EventPoll (guarded by EventPoll::mu_).
  // Partitioned between EventPoll::sources_head_ (plain) and
  // EventPoll::deadline_head_ (sources with active deadline or fired timeout).
  EventSource *poll_prev_{nullptr};
  EventSource *poll_next_{nullptr};

  // Intrusive FIFO ready-queue links owned by EventPoll (guarded by EventPoll::mu_).
  EventSource *ready_prev_{nullptr};
  EventSource *ready_next_{nullptr};

  // Per-event monotonic deadline [ns] owned by EventPoll (guarded by EventPoll::mu_).
  uint64_t deadline_ns_{0};

  std::atomic<uint8_t> in_ready_queue_{0};
  uint8_t poll_flags_{0};
};

}  // namespace uevent
