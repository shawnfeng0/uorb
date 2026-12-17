//
// Copyright (c) 2021 shawnfeng. All rights reserved.
//
#pragma once

//---------------------------------------------------------
// Reference:
// https://github.com/google/glog/blob/master/src/base/mutex.h
//---------------------------------------------------------

#include <pthread.h>
#include <unistd.h>

namespace uorb {
namespace base {

#ifndef UORB_ENABLE_PI_MUTEX
#if defined(__NuttX__)
#define UORB_ENABLE_PI_MUTEX 1
#else
#define UORB_ENABLE_PI_MUTEX 0
#endif
#endif

/// Initialize a pthread mutex with Priority Inheritance (PTHREAD_PRIO_INHERIT)
/// when UORB_ENABLE_PI_MUTEX is enabled and supported. On Apple platforms PI
/// mutexes paired with condvars have quirks, so condvar_safe skips PI on __APPLE__.
inline void InitMutexPI(pthread_mutex_t *mtx, bool condvar_safe = false) noexcept {
#if UORB_ENABLE_PI_MUTEX && (defined(_POSIX_THREAD_PRIO_INHERIT) || defined(PTHREAD_PRIO_INHERIT)) && !defined(__ZEPHYR__)
#if defined(__APPLE__)
  if (!condvar_safe) {
#else
  (void)condvar_safe;
  {
#endif
    pthread_mutexattr_t attr;
    if (pthread_mutexattr_init(&attr) == 0) {
      const int rc = pthread_mutexattr_setprotocol(&attr, PTHREAD_PRIO_INHERIT);
      if (rc == 0 && pthread_mutex_init(mtx, &attr) == 0) {
        pthread_mutexattr_destroy(&attr);
        return;
      }
      pthread_mutexattr_destroy(&attr);
    }
  }
#else
  (void)condvar_safe;
#endif
  (void)pthread_mutex_init(mtx, nullptr);
}

/// The standard Mutex type (PI when UORB_ENABLE_PI_MUTEX != 0; zero-cost static init otherwise).
class Mutex {
 public:
  Mutex(const Mutex &) = delete;
  Mutex(Mutex &&) = delete;
  Mutex &operator=(const Mutex &) = delete;
  Mutex &operator=(Mutex &&) = delete;
#if !UORB_ENABLE_PI_MUTEX && defined(PTHREAD_MUTEX_INITIALIZER)
  constexpr Mutex() noexcept = default;
  ~Mutex() = default;
#else
  Mutex() noexcept { InitMutexPI(&mutex_); }
  ~Mutex() noexcept { pthread_mutex_destroy(&mutex_); }
#endif

  void lock() { pthread_mutex_lock(&mutex_); }
  void unlock() { pthread_mutex_unlock(&mutex_); }

  bool try_lock() noexcept { return 0 == pthread_mutex_trylock(&mutex_); }

  pthread_mutex_t *native_handle() noexcept { return &mutex_; }

 private:
#if !UORB_ENABLE_PI_MUTEX && defined(PTHREAD_MUTEX_INITIALIZER)
  pthread_mutex_t mutex_ = PTHREAD_MUTEX_INITIALIZER;
#else
  pthread_mutex_t mutex_{};
#endif
};

/**
 * @brief A simple scoped lock type.
 *
 * A LockGuard controls Mutex ownership within a scope, releasing
 * ownership in the destructor.
 */
template <typename MutexType = Mutex>
class LockGuard {
 public:
  explicit LockGuard(MutexType &m) : mutex_(m) { mutex_.lock(); }
  ~LockGuard() { mutex_.unlock(); }

  LockGuard(const LockGuard &) = delete;
  LockGuard &operator=(const LockGuard &) = delete;

 private:
  MutexType &mutex_;
};

}  // namespace base
}  // namespace uorb

