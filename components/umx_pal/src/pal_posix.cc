/**
 * @file pal_posix.cc
 * Portable POSIX implementation of umx_pal for Linux, macOS, NuttX, and Zephyr.
 *
 * Strictly restricted to <pthread.h>, <sched.h>, <stdlib.h>, and <time.h>.
 */

#include <umx_pal/pal.h>

#include <pthread.h>
#include <sched.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

namespace umx {
namespace pal {

namespace {

std::atomic<ClockFn> g_clock_hook{nullptr};
std::atomic<AllocFn> g_alloc_fn{nullptr};
std::atomic<FreeFn> g_free_fn{nullptr};

// Clamp each OS timedwait call to 24 hours to avoid 32-bit `time_t` overflow
// on Cortex-M / 32-bit POSIX systems when callers pass INT64_MAX / UINT64_MAX.
constexpr uint64_t kMaxWaitSliceNs = 86400ULL * kNsPerSec;

uint64_t NativeMonotonicTimeNs() noexcept {
  struct timespec ts = {0, 0};
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<uint64_t>(ts.tv_sec) * kNsPerSec +
         static_cast<uint64_t>(ts.tv_nsec);
}

bool NativeTimedWaitRelativeNs(pthread_cond_t *cond, pthread_mutex_t *mu,
                               uint64_t wait_ns) noexcept {
  if (wait_ns > kMaxWaitSliceNs) {
    wait_ns = kMaxWaitSliceNs;
  }
#if defined(__APPLE__)
  struct timespec rel_ts;
  rel_ts.tv_sec = static_cast<time_t>(wait_ns / kNsPerSec);
  rel_ts.tv_nsec = static_cast<long>(wait_ns % kNsPerSec);
  return pthread_cond_timedwait_relative_np(cond, mu, &rel_ts) == 0;
#else
  struct timespec now_ts = {0, 0};
  clock_gettime(CLOCK_MONOTONIC, &now_ts);
  const uint64_t total_ns = static_cast<uint64_t>(now_ts.tv_nsec) + (wait_ns % kNsPerSec);
  struct timespec abs_ts;
  abs_ts.tv_sec = now_ts.tv_sec + static_cast<time_t>(wait_ns / kNsPerSec) +
                  static_cast<time_t>(total_ns / kNsPerSec);
  abs_ts.tv_nsec = static_cast<long>(total_ns % kNsPerSec);
  return pthread_cond_timedwait(cond, mu, &abs_ts) == 0;
#endif
}

}  // namespace

// ============================================================================
// Thread & Clock
// ============================================================================

void ThreadYield() noexcept { sched_yield(); }

uint64_t CurrentThreadId() noexcept {
  const pthread_t self = pthread_self();
  uint64_t id = 0u;
  const size_t copy_len = sizeof(self) < sizeof(id) ? sizeof(self) : sizeof(id);
  ::memcpy(&id, &self, copy_len);
  return id == 0u ? 1u : id;
}

void *Thread::RunEntry(void *raw) noexcept {
  auto *arg = static_cast<TrampolineArg *>(raw);
  if (arg && arg->name[0] != '\0') {
#if defined(__APPLE__)
    (void)pthread_setname_np(arg->name);
#elif defined(__linux__)
    (void)pthread_setname_np(pthread_self(), arg->name);
#endif
  }
  if (arg && arg->fn) {
    arg->fn(arg->ctx);
  }
  return nullptr;
}

bool Thread::Start(ThreadEntryFn fn, void *ctx,
                   const ThreadOptions &opts) noexcept {
  if (!fn || started_) {
    return false;
  }
  arg_.fn = fn;
  arg_.ctx = ctx;
  arg_.name[0] = '\0';
  if (opts.name && opts.name[0] != '\0') {
    size_t i = 0u;
    for (; i < sizeof(arg_.name) - 1u && opts.name[i] != '\0'; ++i) {
      arg_.name[i] = opts.name[i];
    }
    arg_.name[i] = '\0';
  }

  const bool need_attr =
      (opts.stack_bytes > 0u) || (opts.stack_buf != nullptr) ||
      (opts.priority > 0);
  if (!need_attr) {
    if (pthread_create(&storage_.handle, nullptr, &Thread::RunEntry, &arg_) !=
        0) {
      return false;
    }
    started_ = true;
    return true;
  }

  pthread_attr_t attr;
  if (pthread_attr_init(&attr) != 0) {
    return false;
  }

  if (opts.stack_buf != nullptr && opts.stack_bytes > 0u) {
    if (pthread_attr_setstack(&attr, opts.stack_buf, opts.stack_bytes) != 0) {
      pthread_attr_destroy(&attr);
      return false;
    }
  } else if (opts.stack_bytes > 0u) {
    if (pthread_attr_setstacksize(&attr, opts.stack_bytes) != 0) {
      pthread_attr_destroy(&attr);
      return false;
    }
  }

  bool tried_prio = false;
  if (opts.priority > 0) {
#if defined(SCHED_RR)
    struct sched_param sp {};
    int clamped = opts.priority;
#if !defined(__ZEPHYR__)
    const int min_p = sched_get_priority_min(SCHED_RR);
    const int max_p = sched_get_priority_max(SCHED_RR);
    if (min_p >= 0 && max_p >= min_p) {
      if (clamped < min_p) clamped = min_p;
      if (clamped > max_p) clamped = max_p;
    }
#endif
    sp.sched_priority = clamped;
    if (pthread_attr_setschedpolicy(&attr, SCHED_RR) == 0 &&
        pthread_attr_setschedparam(&attr, &sp) == 0) {
#if defined(PTHREAD_EXPLICIT_SCHED)
      (void)pthread_attr_setinheritsched(&attr, PTHREAD_EXPLICIT_SCHED);
#endif
      tried_prio = true;
    }
#endif
  }

  int rc =
      pthread_create(&storage_.handle, &attr, &Thread::RunEntry, &arg_);
  if (rc != 0 && tried_prio) {
    // Gracefully fall back to default scheduling when unprivileged (EPERM).
    pthread_attr_destroy(&attr);
    if (pthread_attr_init(&attr) != 0) {
      return false;
    }
    if (opts.stack_buf != nullptr && opts.stack_bytes > 0u) {
      (void)pthread_attr_setstack(&attr, opts.stack_buf, opts.stack_bytes);
    } else if (opts.stack_bytes > 0u) {
      (void)pthread_attr_setstacksize(&attr, opts.stack_bytes);
    }
    rc = pthread_create(&storage_.handle, &attr, &Thread::RunEntry, &arg_);
  }
  pthread_attr_destroy(&attr);
  if (rc != 0) {
    return false;
  }
  started_ = true;
  return true;
}

void Thread::Join() noexcept {
  if (started_) {
    pthread_join(storage_.handle, nullptr);
    started_ = false;
  }
}

void SetClockHook(ClockFn fn) noexcept {
  g_clock_hook.store(fn, std::memory_order_release);
}

bool HasClockHook() noexcept {
  return g_clock_hook.load(std::memory_order_acquire) != nullptr;
}

uint64_t MonotonicTimeNs() noexcept {
  const ClockFn hook = g_clock_hook.load(std::memory_order_acquire);
  if (UMX_UNLIKELY(hook != nullptr)) {
    return hook();
  }
  return NativeMonotonicTimeNs();
}

// ============================================================================
// Mutex (explicit init/destroy — never assumes PTHREAD_MUTEX_INITIALIZER)
// ============================================================================

Mutex::Mutex() noexcept { pthread_mutex_init(&storage_.handle, nullptr); }

Mutex::~Mutex() noexcept { pthread_mutex_destroy(&storage_.handle); }

void Mutex::Lock() noexcept { pthread_mutex_lock(&storage_.handle); }

void Mutex::Unlock() noexcept { pthread_mutex_unlock(&storage_.handle); }

bool Mutex::TryLock() noexcept {
  return pthread_mutex_trylock(&storage_.handle) == 0;
}

// ============================================================================
// CondVar
// ============================================================================

CondVar::CondVar() noexcept {
#if defined(__APPLE__)
  pthread_cond_init(&storage_.handle, nullptr);
#else
  pthread_condattr_t attr;
  const bool attr_ok = (pthread_condattr_init(&attr) == 0);
  const bool clock_ok =
      attr_ok && (pthread_condattr_setclock(&attr, CLOCK_MONOTONIC) == 0);
  pthread_cond_init(&storage_.handle, clock_ok ? &attr : nullptr);
  if (attr_ok) {
    pthread_condattr_destroy(&attr);
  }
#endif
}

CondVar::~CondVar() noexcept {
#if defined(__APPLE__)
  // Darwin libpthread workaround: ensure any waking broadcast completes before
  // destroying the pthread_cond_t.
  {
    Mutex guard_mu;
    LockGuard<Mutex> lk(guard_mu);
    struct timespec ts = {0, 1};
    pthread_cond_timedwait_relative_np(&storage_.handle, &guard_mu.storage_.handle, &ts);
  }
#endif
  pthread_cond_destroy(&storage_.handle);
}

void CondVar::NotifyOne() noexcept { pthread_cond_signal(&storage_.handle); }

void CondVar::NotifyAll() noexcept { pthread_cond_broadcast(&storage_.handle); }

void CondVar::Wait(Mutex &mu) noexcept {
  pthread_cond_wait(&storage_.handle, &mu.storage_.handle);
}

bool CondVar::WaitForNs(Mutex &mu, uint64_t timeout_ns) noexcept {
  const uint64_t now = MonotonicTimeNs();
  const uint64_t deadline =
      (UINT64_MAX - now < timeout_ns) ? UINT64_MAX : (now + timeout_ns);
  return WaitUntilNs(mu, deadline);
}

bool CondVar::WaitUntilNs(Mutex &mu, uint64_t deadline_ns) noexcept {
  const ClockFn hook = g_clock_hook.load(std::memory_order_acquire);
  if (UMX_UNLIKELY(hook != nullptr)) {
    // Sim-time mode: poll in short 1 ms real-time slices so advancing the
    // virtual clock unblocks waiters promptly even without an explicit signal.
    const uint64_t now = hook();
    if (now >= deadline_ns) {
      return false;
    }
    const bool signaled =
        NativeTimedWaitRelativeNs(&storage_.handle, &mu.storage_.handle, kNsPerMs);
    if (signaled) {
      return hook() < deadline_ns;
    }
    return hook() < deadline_ns;
  }

  for (;;) {
    const uint64_t now = NativeMonotonicTimeNs();
    if (now >= deadline_ns) {
      return false;
    }
    const uint64_t rem = deadline_ns - now;
    const bool clamped = (rem > kMaxWaitSliceNs);
    const uint64_t slice_ns = clamped ? kMaxWaitSliceNs : rem;
    const bool signaled =
        NativeTimedWaitRelativeNs(&storage_.handle, &mu.storage_.handle, slice_ns);
    if (signaled) {
      return true;
    }
    if (!clamped) {
      return NativeMonotonicTimeNs() < deadline_ns;
    }
  }
}

// ============================================================================
// Allocator
// ============================================================================

bool SetAllocator(AllocFn alloc_fn, FreeFn free_fn) noexcept {
  if ((alloc_fn == nullptr) != (free_fn == nullptr)) {
    return false;
  }
  g_alloc_fn.store(alloc_fn, std::memory_order_release);
  g_free_fn.store(free_fn, std::memory_order_release);
  return true;
}

void *Alloc(size_t size) noexcept {
  if (size == 0) {
    return nullptr;
  }
  const AllocFn fn = g_alloc_fn.load(std::memory_order_acquire);
  return fn ? fn(size) : ::malloc(size);
}

void Free(void *ptr) noexcept {
  if (!ptr) {
    return;
  }
  const FreeFn fn = g_free_fn.load(std::memory_order_acquire);
  if (fn) {
    fn(ptr);
  } else {
    ::free(ptr);
  }
}

void *AllocAligned(size_t size, size_t alignment) noexcept {
  // alignment must be a non-zero power of two.
  if (size == 0 || alignment == 0 || (alignment & (alignment - 1)) != 0) {
    return nullptr;
  }
  if (alignment < sizeof(void *)) {
    alignment = sizeof(void *);
  }
  const size_t overhead = alignment - 1 + sizeof(void *);
  if (size > SIZE_MAX - overhead) {
    return nullptr;
  }
  void *raw = Alloc(size + overhead);
  if (!raw) {
    return nullptr;
  }
  const uintptr_t raw_addr = reinterpret_cast<uintptr_t>(raw) + sizeof(void *);
  const uintptr_t aligned_addr =
      (raw_addr + (alignment - 1)) & ~static_cast<uintptr_t>(alignment - 1);
  reinterpret_cast<void **>(aligned_addr)[-1] = raw;
  return reinterpret_cast<void *>(aligned_addr);
}

void FreeAligned(void *aligned_ptr) noexcept {
  if (!aligned_ptr) {
    return;
  }
  void *raw = reinterpret_cast<void **>(aligned_ptr)[-1];
  Free(raw);
}

}  // namespace pal
}  // namespace umx
