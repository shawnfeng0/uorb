/**
 * @file umx_ev.cc
 * Implementation of the generic event loop C API.
 */

#include <umx_ev/umx_ev.h>
#include <umx_pal/pal.h>

#include "event_poll.h"

namespace {

// CEventSource: EventSource backed by C callbacks.
class CEventSource final : public umx::ev::EventSource {
 public:
  CEventSource(umx_ev_ready_fn ready_fn,
               umx_ev_register_fn register_fn,
               umx_ev_unregister_fn unregister_fn,
               umx_ev_ctx_destroy_fn ctx_destroy_fn,
               void *ctx)
      : ready_fn_(ready_fn),
        register_fn_(register_fn),
        unregister_fn_(unregister_fn),
        ctx_destroy_fn_(ctx_destroy_fn),
        ctx_(ctx) {}

  ~CEventSource() override {
    if (ctx_destroy_fn_) ctx_destroy_fn_(ctx_);
  }

  bool is_ready() const override { return ready_fn_(ctx_); }

  umx_ev_err SetWakeup(umx::ev::EventPoll *poll) override {
    const umx_ev_err err = EventSource::SetWakeup(poll);
    if (err != UMX_EV_OK) return err;
    if (register_fn_ && !register_fn_(ctx_)) {
      ClearWakeup();
      return UMX_EV_ERR_INVALID;
    }
    registered_ = true;
    return UMX_EV_OK;
  }

  void OnRemoved() override {
    if (registered_.exchange(false) && unregister_fn_) {
      unregister_fn_(ctx_);
    }
  }

 private:
  umx_ev_ready_fn ready_fn_;
  umx_ev_register_fn register_fn_;
  umx_ev_unregister_fn unregister_fn_;
  umx_ev_ctx_destroy_fn ctx_destroy_fn_;
  void *ctx_;
  std::atomic<bool> registered_{false};
};

// ManualEventSource: built-in thread-safe software-triggered event source.
class ManualEventSource final : public umx::ev::EventSource {
 public:
  bool is_ready() const override {
    return ready_.load(std::memory_order_acquire);
  }

  bool Trigger() override {
    ready_.store(true, std::memory_order_release);
    notify_waiters();
    return true;
  }

  bool Reset() override {
    ready_.store(false, std::memory_order_release);
    return true;
  }

 private:
  std::atomic<bool> ready_{false};
};

// TimerEventSource: built-in monotonic one-shot or periodic timer source.
class TimerEventSource final : public umx::ev::EventSource {
 public:
  TimerEventSource(uint32_t period_ms, bool periodic)
      : period_ms_(period_ms), periodic_(periodic) {}

  bool is_ready() const override { return false; }
  uint32_t timer_period_ms() const override { return period_ms_; }
  bool timer_periodic() const override { return periodic_; }

 private:
  const uint32_t period_ms_;
  const bool periodic_;
};

}  // namespace

// ---- C API implementation ----

const char *umx_ev_strerror(umx_ev_err err) {
  switch (err) {
    case UMX_EV_OK:
      return "OK";
    case UMX_EV_ERR_CANCELED:
      return "Canceled";
    case UMX_EV_ERR_INVALID:
      return "Invalid argument";
    case UMX_EV_ERR_NO_MEM:
      return "Out of memory";
    case UMX_EV_ERR_BUSY:
      return "Resource busy";
    default:
      return "Unknown error";
  }
}

umx_ev_err umx_ev_create(umx_ev_t *ev) {
  static_assert(sizeof(umx_ev_t) == sizeof(void *),
                "umx_ev_t must have same layout as void* for handle wrapper safety");
  if (!ev) {
    return UMX_EV_ERR_INVALID;
  }
  auto *poll = umx::pal::New<umx::ev::EventPoll>();
  if (!poll) {
    return UMX_EV_ERR_NO_MEM;
  }
  ev->_handle = poll;
  return UMX_EV_OK;
}

void umx_ev_destroy(umx_ev_t *ev) {
  if (!ev || !ev->_handle) return;
  auto *poll = reinterpret_cast<umx::ev::EventPoll *>(ev->_handle);
  umx::pal::Delete(poll);
  ev->_handle = nullptr;
}

int umx_ev_loop(umx_ev_t *ev, umx_ev_source_t *ready, int max_ready, int timeout_ms) {
  if (!ev || !ev->_handle || !ready || max_ready <= 0) {
    return UMX_EV_ERR_INVALID;
  }
  auto *poll = reinterpret_cast<umx::ev::EventPoll *>(ev->_handle);
  return poll->WaitSources(ready, max_ready, timeout_ms);
}

umx_ev_err umx_ev_loopbreak(umx_ev_t *ev) {
  if (!ev || !ev->_handle) {
    return UMX_EV_ERR_INVALID;
  }
  auto *poll = reinterpret_cast<umx::ev::EventPoll *>(ev->_handle);
  poll->Stop();
  return UMX_EV_OK;
}

umx_ev_err umx_ev_source_create(umx_ev_source_t *src,
                                umx_ev_ready_fn ready_fn,
                                umx_ev_register_fn register_fn,
                                umx_ev_unregister_fn unregister_fn,
                                umx_ev_ctx_destroy_fn ctx_destroy_fn,
                                void *ctx) {
  if (!src || !ready_fn) {
    return UMX_EV_ERR_INVALID;
  }
  auto *source = umx::pal::New<CEventSource>(
      ready_fn, register_fn, unregister_fn, ctx_destroy_fn, ctx);
  if (!source) {
    return UMX_EV_ERR_NO_MEM;
  }
  src->_handle = source;
  src->data.u64 = 0;
  return UMX_EV_OK;
}

void umx_ev_source_destroy(umx_ev_source_t *src) {
  if (!src || !src->_handle) return;
  auto *es = reinterpret_cast<umx::ev::EventSource *>(src->_handle);
  if (es->is_owned_by_umx_ev()) {
    umx::pal::Delete(es);
  }
  src->_handle = nullptr;
  src->data.u64 = 0;
}

void umx_ev_source_notify(umx_ev_source_t *src) {
  if (!src || !src->_handle) return;
  reinterpret_cast<umx::ev::EventSource *>(src->_handle)->notify_waiters();
}

umx_ev_err umx_ev_add(umx_ev_t *ev, umx_ev_source_t *src, int timeout_ms) {
  if (!ev || !ev->_handle || !src || !src->_handle) {
    return UMX_EV_ERR_INVALID;
  }
  auto *poll = reinterpret_cast<umx::ev::EventPoll *>(ev->_handle);
  auto *es = reinterpret_cast<umx::ev::EventSource *>(src->_handle);
  return poll->Add(*es, timeout_ms, src->data);
}

umx_ev_err umx_ev_remove(umx_ev_t *ev, umx_ev_source_t *src) {
  if (!ev || !ev->_handle || !src || !src->_handle) {
    return UMX_EV_ERR_INVALID;
  }
  auto *poll = reinterpret_cast<umx::ev::EventPoll *>(ev->_handle);
  auto *es = reinterpret_cast<umx::ev::EventSource *>(src->_handle);
  return poll->Remove(*es);
}

bool umx_ev_source_is_bound(umx_ev_source_t *src) {
  if (!src || !src->_handle) return false;
  return reinterpret_cast<umx::ev::EventSource *>(src->_handle)->HasWakeup();
}

umx_ev_err umx_ev_manual_source_create(umx_ev_source_t *src) {
  if (!src) {
    return UMX_EV_ERR_INVALID;
  }
  auto *source = umx::pal::New<ManualEventSource>();
  if (!source) {
    return UMX_EV_ERR_NO_MEM;
  }
  src->_handle = source;
  src->data.u64 = 0;
  return UMX_EV_OK;
}

umx_ev_err umx_ev_manual_source_trigger(umx_ev_source_t *src) {
  if (!src || !src->_handle) {
    return UMX_EV_ERR_INVALID;
  }
  if (!reinterpret_cast<umx::ev::EventSource *>(src->_handle)->Trigger()) {
    return UMX_EV_ERR_INVALID;
  }
  return UMX_EV_OK;
}

umx_ev_err umx_ev_manual_source_reset(umx_ev_source_t *src) {
  if (!src || !src->_handle) {
    return UMX_EV_ERR_INVALID;
  }
  if (!reinterpret_cast<umx::ev::EventSource *>(src->_handle)->Reset()) {
    return UMX_EV_ERR_INVALID;
  }
  return UMX_EV_OK;
}

umx_ev_err umx_ev_timer_source_create(umx_ev_source_t *src, uint32_t period_ms, bool periodic) {
  if (!src || period_ms == 0) {
    return UMX_EV_ERR_INVALID;
  }
  auto *source = umx::pal::New<TimerEventSource>(period_ms, periodic);
  if (!source) {
    return UMX_EV_ERR_NO_MEM;
  }
  src->_handle = source;
  src->data.u64 = 0;
  return UMX_EV_OK;
}
