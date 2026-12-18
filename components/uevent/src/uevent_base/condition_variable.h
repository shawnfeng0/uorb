//
// Copyright (c) 2021 shawnfeng. All rights reserved.
//
#pragma once

#include <errno.h>
#include <pthread.h>
#include <stdint.h>
#include <time.h>

#include <limits>

#include "uevent_base/mutex.h"

namespace uevent {
namespace base {

class ConditionVariableTest;

class ConditionVariable {
 public:
  static constexpr uint64_t kNSecPerSec = 1000000000ULL;
  static constexpr uint64_t kNSecPerMs = 1000000ULL;

  ConditionVariable(const ConditionVariable &) = delete;
  ConditionVariable(ConditionVariable &&) = delete;
  ConditionVariable &operator=(const ConditionVariable &) = delete;
  ConditionVariable &operator=(ConditionVariable &&) = delete;

  ConditionVariable() noexcept {
#ifdef __APPLE__
    pthread_cond_init(&cond_, nullptr);
#else
    pthread_condattr_t attr;
    const bool attr_ready = (pthread_condattr_init(&attr) == 0);
    const bool use_custom_clock =
        attr_ready && (pthread_condattr_setclock(&attr, kWhichClock) == 0);
    pthread_cond_init(&cond_, use_custom_clock ? &attr : nullptr);
    if (attr_ready) {
      pthread_condattr_destroy(&attr);
    }
#endif
  }

  ~ConditionVariable() noexcept {
#ifdef __APPLE__
    {
      Mutex lock;
      LockGuard<Mutex> l(lock);
      struct timespec ts{};
      ts.tv_sec = 0;
      ts.tv_nsec = 1;
      pthread_cond_timedwait_relative_np(&cond_, lock.native_handle(), &ts);
    }
#endif
    pthread_cond_destroy(&cond_);
  }

  void notify_one() noexcept { pthread_cond_signal(&cond_); }

  void notify_all() noexcept { pthread_cond_broadcast(&cond_); }

  void wait(Mutex &lock) noexcept {  // NOLINT
    pthread_cond_wait(&cond_, lock.native_handle());
  }

  template <typename Predicate>
  void wait(Mutex &lock, Predicate p) {  // NOLINT
    while (!p()) wait(lock);
  }

  static constexpr uint64_t kMaxWaitChunkNs = 24ULL * 3600ULL * kNSecPerSec;

  bool wait_until_ns(Mutex &lock, uint64_t deadline_ns) {  // NOLINT
    for (;;) {
      const uint64_t now = now_ns();
      if (now >= deadline_ns) {
        return false;
      }
      const uint64_t rem = deadline_ns - now;
      const uint64_t chunk = (rem > kMaxWaitChunkNs) ? kMaxWaitChunkNs : rem;
#ifdef __APPLE__
      const struct timespec rel_ts = ns_to_timespec(chunk);
      const int rc = pthread_cond_timedwait_relative_np(&cond_, lock.native_handle(), &rel_ts);
#else
      const uint64_t target_ns =
          (UINT64_MAX - now < chunk) ? UINT64_MAX : (now + chunk);
      const struct timespec abs_ts = ns_to_timespec(target_ns);
      const int rc = pthread_cond_timedwait(&cond_, lock.native_handle(), &abs_ts);
#endif
      if (rc == 0) {
        return true;
      }
      if (rc == EINTR) {
        continue;
      }
      if (rc == ETIMEDOUT) {
        if (rem > kMaxWaitChunkNs) {
          continue;
        }
        return false;
      }
      return false;
    }
  }

  template <typename Predicate>
  bool wait_until_ns(Mutex &lock, uint64_t deadline_ns, Predicate p) {  // NOLINT
    while (!p()) {
      const uint64_t now = now_ns();
      if (now >= deadline_ns) {
        return p();
      }
      const uint64_t rem = deadline_ns - now;
      const uint64_t chunk = (rem > kMaxWaitChunkNs) ? kMaxWaitChunkNs : rem;
#ifdef __APPLE__
      const struct timespec rel_ts = ns_to_timespec(chunk);
      const int rc = pthread_cond_timedwait_relative_np(&cond_, lock.native_handle(), &rel_ts);
#else
      const uint64_t target_ns =
          (UINT64_MAX - now < chunk) ? UINT64_MAX : (now + chunk);
      const struct timespec abs_ts = ns_to_timespec(target_ns);
      const int rc = pthread_cond_timedwait(&cond_, lock.native_handle(), &abs_ts);
#endif
      if (rc == 0 || rc == EINTR) {
        continue;
      }
      if (rc == ETIMEDOUT) {
        if (rem > kMaxWaitChunkNs) {
          continue;
        }
        return p();
      }
      return p();
    }
    return true;
  }

  bool wait_for(Mutex &lock, uint32_t time_ms) {  // NOLINT
    return wait_until_ns(lock, add_ms_ns(now_ns(), time_ms));
  }

  template <typename Predicate>
  bool wait_for(Mutex &lock, uint32_t time_ms, Predicate p) {  // NOLINT
    return wait_until_ns(lock, add_ms_ns(now_ns(), time_ms), p);
  }

  pthread_cond_t *native_handle() { return &cond_; }

  // Utility: get current monotonic time in nanoseconds
  static uint64_t now_ns() {
    struct timespec ts{};
    clock_gettime(kWhichClock, &ts);
    if (ts.tv_sec < 0) {
      return 0u;
    }
    return static_cast<uint64_t>(ts.tv_sec) * kNSecPerSec +
           static_cast<uint64_t>(ts.tv_nsec);
  }

  // Utility: saturating addition of milliseconds to a nanosecond timestamp
  static uint64_t add_ms_ns(uint64_t base_ns, uint32_t ms) {
    const uint64_t delta = static_cast<uint64_t>(ms) * kNSecPerMs;
    return (UINT64_MAX - base_ns < delta) ? UINT64_MAX : (base_ns + delta);
  }

  // Utility: split nanoseconds into clamped struct timespec
  static struct timespec ns_to_timespec(uint64_t ns) {
    struct timespec ts{};
    const uint64_t sec = ns / kNSecPerSec;
    const uint64_t nsec = ns % kNSecPerSec;
    const uint64_t max_sec = static_cast<uint64_t>(std::numeric_limits<time_t>::max());
    if (sec > max_sec) {
      ts.tv_sec = std::numeric_limits<time_t>::max();
      ts.tv_nsec = static_cast<long>(kNSecPerSec - 1ULL);
    } else {
      ts.tv_sec = static_cast<time_t>(sec);
      ts.tv_nsec = static_cast<long>(nsec);
    }
    return ts;
  }

  // Utility: get current monotonic time
  static struct timespec get_now() {
    struct timespec ts{};
    clock_gettime(kWhichClock, &ts);
    return ts;
  }

  // Utility: add milliseconds to a timespec
  static struct timespec timespec_add_ms(const struct timespec &ts, uint32_t ms) {
    static const int64_t kNSecPerS = 1000000000LL;
    struct timespec result = ts;
    result.tv_sec += ms / 1000;
    result.tv_nsec += (ms % 1000) * 1000000LL;
    if (result.tv_nsec >= kNSecPerS) {
      result.tv_sec += result.tv_nsec / kNSecPerS;
      result.tv_nsec %= kNSecPerS;
    }
    return result;
  }

 private:
  friend class ConditionVariableTest;
  pthread_cond_t cond_{};
  static const clockid_t kWhichClock = CLOCK_MONOTONIC;
};

}  // namespace base
}  // namespace uevent
