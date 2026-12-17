//
// Copyright (c) 2025 shawnfeng. All rights reserved.
//

#include <uevent/uevent_source.h>

#include <pthread.h>

#include <cstdint>

#include "event_poll.h"
#include "uevent_base/mutex.h"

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

#ifndef UEVENT_NOTIFY_STRIPES
#if UINTPTR_MAX <= 0xFFFFFFFFu
#define UEVENT_NOTIFY_STRIPES 1u
#else
#define UEVENT_NOTIFY_STRIPES 4u
#endif
#endif

static_assert(sizeof(uevent::EventSource) <= (UINTPTR_MAX > 0xFFFFFFFFu ? 72u : 48u),
              "EventSource size regression");

namespace {

pthread_once_t g_notify_stripes_once = PTHREAD_ONCE_INIT;
pthread_mutex_t g_notify_stripes[UEVENT_NOTIFY_STRIPES];

void InitNotifyStripes() {
  for (size_t i = 0u; i < UEVENT_NOTIFY_STRIPES; ++i) {
    uevent::base::InitMutexPI(&g_notify_stripes[i], false);
  }
}

size_t NotifyStripeIdx(const uevent::EventSource *src) {
  return (UEVENT_NOTIFY_STRIPES <= 1u)
             ? 0u
             : ((reinterpret_cast<uintptr_t>(src) >> 6u) % UEVENT_NOTIFY_STRIPES);
}

void NotifyStripeLock(const uevent::EventSource *src) {
  (void)pthread_once(&g_notify_stripes_once, InitNotifyStripes);
  pthread_mutex_lock(&g_notify_stripes[NotifyStripeIdx(src)]);
}

void NotifyStripeUnlock(const uevent::EventSource *src) {
  pthread_mutex_unlock(&g_notify_stripes[NotifyStripeIdx(src)]);
}

}  // namespace

namespace uevent {

void EventSource::notify_waiters() {
  if (!wakeup_.load(std::memory_order_acquire)) {
    return;
  }
  // Dekker ordering: pairs with in_ready_queue_=0 + barrier before is_ready()
  // in EventPoll::WaitImpl(). Skips striped lock and EventPoll::mu_ when
  // this source is already queued for delivery.
#if UEVENT_TSAN_ENABLED
  if (in_ready_queue_.fetch_or(0u, std::memory_order_seq_cst) != 0u) {
    return;
  }
#else
  std::atomic_thread_fence(std::memory_order_seq_cst);
  if (in_ready_queue_.load(std::memory_order_acquire) != 0u) {
    return;
  }
#endif
  NotifyStripeLock(this);
  auto *poll = wakeup_.load(std::memory_order_relaxed);
  if (poll) poll->NotifyReady(this);
  NotifyStripeUnlock(this);
}

void EventSource::ClearWakeup() {
  NotifyStripeLock(this);
  wakeup_.store(nullptr, std::memory_order_release);
  NotifyStripeUnlock(this);
}

}  // namespace uevent
