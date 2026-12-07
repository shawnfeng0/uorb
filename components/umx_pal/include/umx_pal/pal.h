/**
 * @file pal.h
 * Portable Platform Abstraction Layer (PAL) for UMX and umx_ev.
 *
 * Provides the 5 minimal OS primitives required by core layers:
 *   1. Monotonic clock (with pluggable sim-time hook)
 *   2. Thread yield & CPU spin-relax hints
 *   3. Mutex + RAII guards (explicit init/destroy for RTOS compatibility)
 *   4. Condition variable with monotonic nanosecond waits
 *   5. Pluggable memory allocator + alignment-safe helpers
 *
 * Zero exceptions, zero RTTI, zero STL containers, zero <chrono>.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <atomic>
#include <new>
#include <utility>

#include <umx_pal/pal_types_posix.h>

#if defined(__GNUC__) || defined(__clang__)
#define UMX_LIKELY(x) __builtin_expect(!!(x), 1)
#define UMX_UNLIKELY(x) __builtin_expect(!!(x), 0)
#else
#define UMX_LIKELY(x) (x)
#define UMX_UNLIKELY(x) (x)
#endif

namespace umx {
namespace pal {

// ============================================================================
// Constants & Architecture Hints
// ============================================================================

#if defined(__ARM_ARCH_6M__) || defined(__ARM_ARCH_7M__) || \
    defined(__ARM_ARCH_7EM__) || defined(__ARM_ARCH_8M_BASE__) || \
    defined(__ARM_ARCH_8M_MAIN__)
constexpr size_t kCacheLineSize = sizeof(void *);
#ifndef UMX_SINGLE_CORE_MCU
#define UMX_SINGLE_CORE_MCU 1
#endif
#elif defined(__APPLE__) && defined(__aarch64__)
constexpr size_t kCacheLineSize = 128;
#ifndef UMX_SINGLE_CORE_MCU
#define UMX_SINGLE_CORE_MCU 0
#endif
#else
constexpr size_t kCacheLineSize = 64;
#ifndef UMX_SINGLE_CORE_MCU
#define UMX_SINGLE_CORE_MCU 0
#endif
#endif

/// Conservative cache-line isolation stride for cross-platform SHM layouts.
constexpr size_t kShmCacheLineSize = 128;

constexpr uint64_t kNsPerUs = 1000ULL;
constexpr uint64_t kNsPerMs = 1000000ULL;
constexpr uint64_t kNsPerSec = 1000000000ULL;

/// Yield the current OS / RTOS thread time slice.
void ThreadYield() noexcept;

/// Architecture-level spin-loop hint (zero syscall).
inline void CpuRelax() noexcept {
#if defined(__aarch64__) || defined(__arm__)
  __asm__ __volatile__("yield" ::: "memory");
#elif defined(__x86_64__) || defined(__i386__)
  __asm__ __volatile__("pause" ::: "memory");
#else
  std::atomic_signal_fence(std::memory_order_seq_cst);
#endif
}

/// Single-core MCU safe relax: yields on Cortex-M (where `yield` is a NOP)
/// to avoid priority-inversion livelock; uses CpuRelax() on SMP targets.
inline void PauseOrYield() noexcept {
#if UMX_SINGLE_CORE_MCU
  ThreadYield();
#else
  CpuRelax();
#endif
}

/// Bounded spin-backoff step for short contention loops.
/// Immediately yields on single-core MCUs; relaxes briefly then yields on SMP.
inline void SpinBackoffStep(uint32_t iter) noexcept {
#if UMX_SINGLE_CORE_MCU
  (void)iter;
  ThreadYield();
#else
  if (iter < 16u) {
    CpuRelax();
  } else {
    ThreadYield();
  }
#endif
}

/// Return a non-zero identifier for the calling OS / RTOS thread.
uint64_t CurrentThreadId() noexcept;

// ============================================================================
// Minimal Explicit Thread (Zero Heap Allocation, RTOS Stack-Size Aware)
// ============================================================================

using ThreadEntryFn = void (*)(void *ctx);

struct ThreadOptions {
  size_t stack_bytes{0u};    ///< 0 => OS / RTOS default stack size
  void *stack_buf{nullptr};  ///< Optional caller-provided static stack buffer (RTOS)
  int priority{0};           ///< 0 => default priority; >0 => RTOS/POSIX priority
  const char *name{nullptr}; ///< Optional thread name (truncated to 15 chars)
};

class Thread {
 public:
  Thread() noexcept = default;
  ~Thread() noexcept { Join(); }

  Thread(const Thread &) = delete;
  Thread(Thread &&) = delete;
  Thread &operator=(const Thread &) = delete;
  Thread &operator=(Thread &&) = delete;

  bool Start(ThreadEntryFn fn, void *ctx,
             const ThreadOptions &opts = ThreadOptions{}) noexcept;
  void Join() noexcept;
  bool joinable() const noexcept { return started_; }

 private:
  struct TrampolineArg {
    ThreadEntryFn fn{nullptr};
    void *ctx{nullptr};
    char name[16]{};
  };

  static void *RunEntry(void *raw) noexcept;

  detail::NativeThreadStorage storage_{};
  TrampolineArg arg_{};
  bool started_{false};
};

// ============================================================================
// Monotonic Clock & Sim-Time Hook
// ============================================================================

using ClockFn = uint64_t (*)(void);

/// Return current monotonic timestamp in nanoseconds.
uint64_t MonotonicTimeNs() noexcept;

/// Install a custom monotonic clock hook (e.g. for deterministic simulation or
/// fast timeout unit tests). Pass nullptr to restore the native OS clock.
void SetClockHook(ClockFn fn) noexcept;

/// Return true if a custom clock hook is currently active.
bool HasClockHook() noexcept;

// ============================================================================
// Mutex & Scoped Lock Guards
// ============================================================================

class CondVar;

class Mutex {
 public:
  Mutex() noexcept;
  ~Mutex() noexcept;

  Mutex(const Mutex &) = delete;
  Mutex(Mutex &&) = delete;
  Mutex &operator=(const Mutex &) = delete;
  Mutex &operator=(Mutex &&) = delete;

  void Lock() noexcept;
  void Unlock() noexcept;
  bool TryLock() noexcept;

 private:
  friend class CondVar;
  detail::NativeMutexStorage storage_{};
};

template <typename MutexType = Mutex>
class LockGuard {
 public:
  explicit LockGuard(MutexType &mu) noexcept : mu_(mu) { mu_.Lock(); }
  ~LockGuard() noexcept { mu_.Unlock(); }

  LockGuard(const LockGuard &) = delete;
  LockGuard &operator=(const LockGuard &) = delete;

 private:
  MutexType &mu_;
};

template <typename MutexType = Mutex>
class UniqueLock {
 public:
  explicit UniqueLock(MutexType &mu) noexcept : mu_(&mu), owns_(true) {
    mu_->Lock();
  }
  UniqueLock(MutexType &mu, bool defer_lock) noexcept : mu_(&mu), owns_(false) {
    if (!defer_lock) {
      mu_->Lock();
      owns_ = true;
    }
  }
  ~UniqueLock() noexcept {
    if (owns_) {
      mu_->Unlock();
    }
  }

  UniqueLock(const UniqueLock &) = delete;
  UniqueLock &operator=(const UniqueLock &) = delete;

  void Lock() noexcept {
    if (!owns_) {
      mu_->Lock();
      owns_ = true;
    }
  }

  void Unlock() noexcept {
    if (owns_) {
      owns_ = false;
      mu_->Unlock();
    }
  }

  bool OwnsLock() const noexcept { return owns_; }
  MutexType *mutex() noexcept { return mu_; }

 private:
  MutexType *mu_;
  bool owns_;
};

// ============================================================================
// Condition Variable (Monotonic Nanosecond Waits)
// ============================================================================

class CondVar {
 public:
  CondVar() noexcept;
  ~CondVar() noexcept;

  CondVar(const CondVar &) = delete;
  CondVar(CondVar &&) = delete;
  CondVar &operator=(const CondVar &) = delete;
  CondVar &operator=(CondVar &&) = delete;

  void NotifyOne() noexcept;
  void NotifyAll() noexcept;

  /// Block until notified (caller must hold `mu`, handle spurious wakeups).
  void Wait(Mutex &mu) noexcept;

  /// Block up to `timeout_ns` nanoseconds. Returns false if timeout expired.
  bool WaitForNs(Mutex &mu, uint64_t timeout_ns) noexcept;

  /// Block until monotonic `deadline_ns`. Returns false if `MonotonicTimeNs() >= deadline_ns`.
  bool WaitUntilNs(Mutex &mu, uint64_t deadline_ns) noexcept;

  template <typename Predicate>
  void Wait(Mutex &mu, Predicate pred) {
    while (!pred()) {
      Wait(mu);
    }
  }

  template <typename Predicate>
  bool WaitUntilNs(Mutex &mu, uint64_t deadline_ns, Predicate pred) {
    while (!pred()) {
      if (!WaitUntilNs(mu, deadline_ns)) {
        return pred();
      }
    }
    return true;
  }

  template <typename Predicate>
  bool WaitForNs(Mutex &mu, uint64_t timeout_ns, Predicate pred) {
    const uint64_t now = MonotonicTimeNs();
    const uint64_t deadline =
        (UINT64_MAX - now < timeout_ns) ? UINT64_MAX : (now + timeout_ns);
    return WaitUntilNs(mu, deadline, pred);
  }

 private:
  detail::NativeCondVarStorage storage_{};
};

// ============================================================================
// Pluggable Allocator & Exception-Free Construction Helpers
// ============================================================================

using AllocFn = void *(*)(size_t size);
using FreeFn = void (*)(void *ptr);

/// Install custom allocator hooks (must pass both non-null, or both nullptr to
/// restore default malloc/free). Returns false if only one is nullptr.
bool SetAllocator(AllocFn alloc_fn, FreeFn free_fn) noexcept;

void *Alloc(size_t size) noexcept;
void Free(void *ptr) noexcept;

/// Portable power-of-two aligned allocation built on top of Alloc()/Free()
/// (works with any custom RTOS pool allocator without needing posix_memalign).
void *AllocAligned(size_t size, size_t alignment) noexcept;
void FreeAligned(void *aligned_ptr) noexcept;

/// Exception-free object allocation & construction via umx::pal::Alloc.
template <typename T, typename... Args>
T *New(Args &&...args) noexcept {
  void *mem = (alignof(T) > alignof(::max_align_t))
                  ? AllocAligned(sizeof(T), alignof(T))
                  : Alloc(sizeof(T));
  if (!mem) {
    return nullptr;
  }
  return ::new (mem) T(std::forward<Args>(args)...);
}

template <typename T>
void Delete(T *ptr) noexcept {
  if (!ptr) {
    return;
  }
  const bool over_aligned = (alignof(T) > alignof(::max_align_t));
  ptr->~T();
  if (over_aligned) {
    FreeAligned(ptr);
  } else {
    Free(ptr);
  }
}

}  // namespace pal
}  // namespace umx
