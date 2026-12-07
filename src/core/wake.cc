#include <umx/wake.h>

#include <new>
#include <stddef.h>
#include <stdint.h>

#include <umx_pal/pal.h>

#if UMX_ENABLE_SHM
#include <errno.h>
#include <limits.h>
#include <time.h>
#include <unistd.h>
#if defined(__linux__)
#include <linux/futex.h>
#include <sys/syscall.h>
#elif defined(__APPLE__)
#include <os/clock.h>
#include <os/os_sync_wait_on_address.h>
#endif
#endif

#if defined(__SANITIZE_THREAD__)
#define UMX_TSAN_ACTIVE 1
#elif defined(__has_feature)
#if __has_feature(thread_sanitizer)
#define UMX_TSAN_ACTIVE 1
#endif
#endif

namespace umx {

namespace {

constexpr uint64_t kSimClockSliceNs = 1ULL * pal::kNsPerMs;

// ============================================================================
// Portable Zero-Heap Intra-Process Parking Table (MCU/RTOS + Multi-Any Hub)
// ============================================================================

#if !(UMX_ENABLE_SHM && (defined(__linux__) || defined(__APPLE__)))
#define UMX_WAKE_USE_INTRA_BUCKETS 1
#endif

#if defined(UMX_WAKE_USE_INTRA_BUCKETS)
constexpr size_t kWakeBucketCount = 4u;

struct WakeBucket {
  pal::Mutex mu;
  pal::CondVar cv;
};
#endif

struct AnyWaiterNode {
  const WaitChannelItem *items{nullptr};
  size_t count{0u};
  pal::CondVar cv{};
  bool signaled{false};
  AnyWaiterNode *prev{nullptr};
  AnyWaiterNode *next{nullptr};
};

// Zero-heap targeted multi-channel waiter registry (REQ-CORE-08):
// Eliminates global broadcast thundering herd when multiple tiered EventLoops
// sleep concurrently on RTOS/intra-process channels.
struct AnyWakeRegistry {
  pal::Mutex mu;
  AnyWaiterNode *head{nullptr};
  std::atomic<uint32_t> waiters{0u};
};

// Placement-constructed once via 32-bit spin-init (avoids __cxa_guard / __cxa_atexit on RTOS).
struct IntraWakeState {
  std::atomic<uint32_t> init_state{0u};  // 0=uninit, 1=initing, 2=ready
#if defined(UMX_WAKE_USE_INTRA_BUCKETS)
  alignas(WakeBucket) uint8_t buckets_raw[kWakeBucketCount * sizeof(WakeBucket)];
#endif
  alignas(AnyWakeRegistry) uint8_t any_raw[sizeof(AnyWakeRegistry)];

  void EnsureInit() noexcept {
    if (UMX_LIKELY(init_state.load(std::memory_order_acquire) == 2u)) {
      return;
    }
    uint32_t expected = 0u;
    if (init_state.compare_exchange_strong(expected, 1u,
                                           std::memory_order_acq_rel,
                                           std::memory_order_acquire)) {
#if defined(UMX_WAKE_USE_INTRA_BUCKETS)
      for (size_t i = 0; i < kWakeBucketCount; ++i) {
        ::new (buckets_raw + i * sizeof(WakeBucket)) WakeBucket();
      }
#endif
      ::new (any_raw) AnyWakeRegistry();
      init_state.store(2u, std::memory_order_release);
      return;
    }
    while (init_state.load(std::memory_order_acquire) != 2u) {
      pal::CpuRelax();
    }
  }

#if defined(UMX_WAKE_USE_INTRA_BUCKETS)
  WakeBucket &BucketFor(const void *addr) noexcept {
    EnsureInit();
    const size_t idx =
        (reinterpret_cast<uintptr_t>(addr) >> 7u) & (kWakeBucketCount - 1u);
    return *reinterpret_cast<WakeBucket *>(buckets_raw +
                                           idx * sizeof(WakeBucket));
  }
#endif

  AnyWakeRegistry &AnyReg() noexcept {
    EnsureInit();
    return *reinterpret_cast<AnyWakeRegistry *>(any_raw);
  }
};

IntraWakeState g_intra_wake;

void NotifyTargetedAnyWaiters(const ChannelHotHeader *hot) noexcept {
  if (!hot || g_intra_wake.init_state.load(std::memory_order_acquire) != 2u) {
    return;
  }
  AnyWakeRegistry &reg = g_intra_wake.AnyReg();
  if (UMX_LIKELY(reg.waiters.load(std::memory_order_seq_cst) == 0u)) {
    return;
  }
  pal::LockGuard<pal::Mutex> lk(reg.mu);
  for (AnyWaiterNode *n = reg.head; n != nullptr; n = n->next) {
    for (size_t i = 0u; i < n->count; ++i) {
      if (n->items[i].hot == hot) {
        n->signaled = true;
        n->cv.NotifyOne();
        break;
      }
    }
  }
}

// ============================================================================
// OS Kernel Wait / Wake Backends (Linux futex / macOS os_sync / RTOS CondVar)
// ============================================================================

enum class KernelWaitStatus : uint8_t {
  kWokenOrChanged = 0,
  kTimedOut = 1,
  kInterrupted = 2,
};

#if UMX_ENABLE_SHM && defined(__linux__)

struct timespec RealMonotonicDeadlineTs(uint64_t rel_ns) noexcept {
  struct timespec ts {};
  ::clock_gettime(CLOCK_MONOTONIC, &ts);
  const uint64_t sec_add = rel_ns / pal::kNsPerSec;
  const uint64_t nsec_add = rel_ns % pal::kNsPerSec;
  ts.tv_sec += static_cast<time_t>(sec_add);
  ts.tv_nsec += static_cast<long>(nsec_add);
  if (ts.tv_nsec >= static_cast<long>(pal::kNsPerSec)) {
    ts.tv_sec += 1;
    ts.tv_nsec -= static_cast<long>(pal::kNsPerSec);
  }
  return ts;
}

void KernelWakeAll(std::atomic<uint32_t> *bell, bool shared) noexcept {
  const int op = shared ? FUTEX_WAKE : FUTEX_WAKE_PRIVATE;
  (void)::syscall(SYS_futex, reinterpret_cast<uint32_t *>(bell), op, INT_MAX,
                  nullptr, nullptr, 0);
}

KernelWaitStatus KernelWaitSingle(std::atomic<uint32_t> *bell, uint32_t expected,
                                  bool shared, bool infinite,
                                  uint64_t rel_ns) noexcept {
  const int op = shared ? FUTEX_WAIT_BITSET : FUTEX_WAIT_BITSET_PRIVATE;
  struct timespec abs_ts {};
  const struct timespec *ts_ptr = nullptr;
  if (!infinite) {
    if (rel_ns == 0u) {
      return KernelWaitStatus::kTimedOut;
    }
    abs_ts = RealMonotonicDeadlineTs(rel_ns);
    ts_ptr = &abs_ts;
  }
  const long rc = ::syscall(SYS_futex, reinterpret_cast<uint32_t *>(bell), op,
                            expected, ts_ptr, nullptr, FUTEX_BITSET_MATCH_ANY);
  if (rc == 0) {
    return KernelWaitStatus::kWokenOrChanged;
  }
  const int e = errno;
  if (e == ETIMEDOUT) {
    return KernelWaitStatus::kTimedOut;
  }
  if (e == EINTR) {
    return KernelWaitStatus::kInterrupted;
  }
  // EAGAIN (value already changed) or transient error: re-evaluate predicate.
  return KernelWaitStatus::kWokenOrChanged;
}

#if defined(SYS_futex_waitv) && defined(FUTEX_WAITV_MAX) && defined(FUTEX_32)
#define UMX_HAS_LINUX_FUTEX_WAITV 1
#endif

#elif UMX_ENABLE_SHM && defined(__APPLE__)

void KernelWakeAll(std::atomic<uint32_t> *bell, bool shared) noexcept {
  const os_sync_wake_by_address_flags_t flags =
      shared ? OS_SYNC_WAKE_BY_ADDRESS_SHARED : OS_SYNC_WAKE_BY_ADDRESS_NONE;
  (void)::os_sync_wake_by_address_all(reinterpret_cast<void *>(bell),
                                      sizeof(uint32_t), flags);
}

KernelWaitStatus KernelWaitSingle(std::atomic<uint32_t> *bell, uint32_t expected,
                                  bool shared, bool infinite,
                                  uint64_t rel_ns) noexcept {
  const os_sync_wait_on_address_flags_t flags =
      shared ? OS_SYNC_WAIT_ON_ADDRESS_SHARED : OS_SYNC_WAIT_ON_ADDRESS_NONE;
  int rc = 0;
  if (infinite) {
    rc = ::os_sync_wait_on_address(reinterpret_cast<void *>(bell),
                                   static_cast<uint64_t>(expected),
                                   sizeof(uint32_t), flags);
  } else {
    if (rel_ns == 0u) {
      return KernelWaitStatus::kTimedOut;
    }
    rc = ::os_sync_wait_on_address_with_timeout(
        reinterpret_cast<void *>(bell), static_cast<uint64_t>(expected),
        sizeof(uint32_t), flags, OS_CLOCK_MACH_ABSOLUTE_TIME, rel_ns);
  }
  if (rc >= 0) {
    return KernelWaitStatus::kWokenOrChanged;
  }
  const int e = errno;
  if (e == ETIMEDOUT) {
    return KernelWaitStatus::kTimedOut;
  }
  if (e == EINTR) {
    return KernelWaitStatus::kInterrupted;
  }
  return KernelWaitStatus::kWokenOrChanged;
}

#else

void KernelWakeAll(std::atomic<uint32_t> *bell, bool /*shared*/) noexcept {
  WakeBucket &b = g_intra_wake.BucketFor(bell);
  {
    pal::LockGuard<pal::Mutex> lk(b.mu);
  }
  b.cv.NotifyAll();
}

KernelWaitStatus KernelWaitSingle(std::atomic<uint32_t> *bell, uint32_t expected,
                                  bool /*shared*/, bool infinite,
                                  uint64_t rel_ns) noexcept {
  WakeBucket &b = g_intra_wake.BucketFor(bell);
  pal::LockGuard<pal::Mutex> lk(b.mu);
  auto changed = [&]() noexcept {
    return bell->load(std::memory_order_acquire) != expected;
  };
  if (changed()) {
    return KernelWaitStatus::kWokenOrChanged;
  }
  if (infinite) {
    b.cv.Wait(b.mu, changed);
    return KernelWaitStatus::kWokenOrChanged;
  }
  if (rel_ns == 0u) {
    return KernelWaitStatus::kTimedOut;
  }
  const bool ok = b.cv.WaitForNs(b.mu, rel_ns, changed);
  return ok ? KernelWaitStatus::kWokenOrChanged : KernelWaitStatus::kTimedOut;
}

#endif

struct SingleWaiterGuard {
  ChannelHotHeader *hot;
  explicit SingleWaiterGuard(ChannelHotHeader *h) noexcept : hot(h) {
    hot->waiters.fetch_add(1u, std::memory_order_seq_cst);
  }
  ~SingleWaiterGuard() noexcept {
    hot->waiters.fetch_sub(1u, std::memory_order_acq_rel);
  }
  SingleWaiterGuard(const SingleWaiterGuard &) = delete;
  SingleWaiterGuard &operator=(const SingleWaiterGuard &) = delete;
};

struct MultiWaiterGuard {
  const WaitChannelItem *items;
  size_t count;
  AnyWaiterNode *node;
  MultiWaiterGuard(const WaitChannelItem *it, size_t n,
                   AnyWaiterNode *waiter_node = nullptr) noexcept
      : items(it), count(n), node(waiter_node) {
    if (node) {
      node->items = it;
      node->count = n;
      node->signaled = false;
      AnyWakeRegistry &reg = g_intra_wake.AnyReg();
      {
        pal::LockGuard<pal::Mutex> lk(reg.mu);
        node->prev = nullptr;
        node->next = reg.head;
        if (reg.head) {
          reg.head->prev = node;
        }
        reg.head = node;
      }
      reg.waiters.fetch_add(1u, std::memory_order_seq_cst);
    }
    for (size_t i = 0; i < count; ++i) {
      items[i].hot->waiters.fetch_add(1u, std::memory_order_seq_cst);
    }
  }
  ~MultiWaiterGuard() noexcept {
    for (size_t i = 0; i < count; ++i) {
      items[i].hot->waiters.fetch_sub(1u, std::memory_order_acq_rel);
    }
    if (node) {
      AnyWakeRegistry &reg = g_intra_wake.AnyReg();
      reg.waiters.fetch_sub(1u, std::memory_order_acq_rel);
      pal::LockGuard<pal::Mutex> lk(reg.mu);
      if (node->prev) {
        node->prev->next = node->next;
      } else if (reg.head == node) {
        reg.head = node->next;
      }
      if (node->next) {
        node->next->prev = node->prev;
      }
      node->prev = nullptr;
      node->next = nullptr;
    }
  }
  MultiWaiterGuard(const MultiWaiterGuard &) = delete;
  MultiWaiterGuard &operator=(const MultiWaiterGuard &) = delete;
};

bool CheckAnyReady(const WaitChannelItem *items, size_t count,
                   size_t *out_ready_idx) noexcept {
  for (size_t i = 0; i < count; ++i) {
    (void)items[i].hot->published_count.load(std::memory_order_seq_cst);
    if (items[i].pred(items[i].ctx)) {
      if (out_ready_idx) {
        *out_ready_idx = i;
      }
      return true;
    }
  }
  return false;
}

}  // namespace

// ============================================================================
// Public ChannelWake API
// ============================================================================

bool WakeSupportsNativeWaitv() noexcept {
#if defined(UMX_HAS_LINUX_FUTEX_WAITV)
  static std::atomic<int32_t> s_cached{-1};
  int32_t v = s_cached.load(std::memory_order_acquire);
  if (v >= 0) {
    return v == 1;
  }
  // Probe kernel support with an immediate-return dummy futex_waitv (val mismatch -> EAGAIN).
  uint32_t dummy = 0u;
  struct futex_waitv wv {};
  wv.val = 1u;  // Mismatch => returns EAGAIN immediately on kernels with futex_waitv
  wv.uaddr = reinterpret_cast<uintptr_t>(&dummy);
  wv.flags = FUTEX_32 | FUTEX_PRIVATE_FLAG;
  wv.__reserved = 0u;
  const long rc = ::syscall(SYS_futex_waitv, &wv, 1u, 0u, nullptr, 0);
  const bool supported = (rc >= 0) || (errno != ENOSYS);
  s_cached.store(supported ? 1 : 0, std::memory_order_release);
  return supported;
#else
  return false;
#endif
}

void NotifyChannel(ChannelHotHeader *hot, bool shared) noexcept {
  if (!hot) {
    return;
  }
  // Vyukov Eventcount zero-RMW fast path:
  // Order prior payload/state writes before inspecting `waiters`.
#if !defined(UMX_TSAN_ACTIVE)
  std::atomic_thread_fence(std::memory_order_seq_cst);
#endif
  if (UMX_LIKELY(hot->waiters.load(std::memory_order_seq_cst) == 0u)) {
    return;
  }
  hot->bell.fetch_add(1u, std::memory_order_seq_cst);
  KernelWakeAll(&hot->bell, shared);
  NotifyTargetedAnyWaiters(hot);
}

umx_err WaitChannelBell(ChannelHotHeader *hot, bool (*pred)(void *ctx),
                        void *ctx, int64_t timeout_ns, const WakeOptions &opts,
                        const std::atomic<bool> *cancel) noexcept {
  if (!hot || !pred) {
    return UMX_ERR_INVALID;
  }
  if (cancel && cancel->load(std::memory_order_acquire)) {
    return UMX_ERR_CANCELED;
  }
  if (pred(ctx)) {
    return UMX_OK;
  }
  if (timeout_ns == 0) {
    return UMX_ERR_TIMEOUT;
  }

  const bool infinite = (timeout_ns < 0);
  const uint64_t start_ns = infinite ? 0u : pal::MonotonicTimeNs();
  const uint64_t deadline_ns =
      infinite ? 0u : (start_ns + static_cast<uint64_t>(timeout_ns));

  // Phase 1: Brief adaptive spin (check clock only every 32 iterations).
  for (uint32_t spin = 0; spin < opts.spin_iters; ++spin) {
    pal::CpuRelax();
    if (pred(ctx)) {
      return UMX_OK;
    }
    if (cancel && cancel->load(std::memory_order_acquire)) {
      return UMX_ERR_CANCELED;
    }
    if (!infinite && ((spin & 31u) == 31u)) {
      if (pal::MonotonicTimeNs() >= deadline_ns) {
        return pred(ctx) ? UMX_OK : UMX_ERR_TIMEOUT;
      }
    }
  }

  // Phase 2: Park via kernel futex / os_sync_wait_on_address / PAL CondVar.
  SingleWaiterGuard guard(hot);
  for (;;) {
    const uint32_t bell_snap = hot->bell.load(std::memory_order_seq_cst);
    // Synchronize with writer's seq_cst published_count increment (Dekker pair).
    (void)hot->published_count.load(std::memory_order_seq_cst);
    if (pred(ctx)) {
      return UMX_OK;
    }
    if (cancel && cancel->load(std::memory_order_acquire)) {
      return UMX_ERR_CANCELED;
    }

    uint64_t wait_slice_ns = 0u;
    bool slice_infinite = infinite;
    if (!infinite) {
      const uint64_t now_ns = pal::MonotonicTimeNs();
      if (now_ns >= deadline_ns) {
        return pred(ctx) ? UMX_OK : UMX_ERR_TIMEOUT;
      }
      wait_slice_ns = deadline_ns - now_ns;
      if (pal::HasClockHook() && wait_slice_ns > kSimClockSliceNs) {
        wait_slice_ns = kSimClockSliceNs;
      }
    }

    const KernelWaitStatus st = KernelWaitSingle(
        &hot->bell, bell_snap, opts.shared, slice_infinite, wait_slice_ns);
    if (st == KernelWaitStatus::kInterrupted) {
      return UMX_ERR_CANCELED;
    }
    if (st == KernelWaitStatus::kTimedOut && !infinite) {
      if (pred(ctx)) {
        return UMX_OK;
      }
      if (!pal::HasClockHook() || pal::MonotonicTimeNs() >= deadline_ns) {
        return UMX_ERR_TIMEOUT;
      }
    }
  }
}

umx_err WaitAnyChannel(const WaitChannelItem *items, size_t count,
                       int64_t timeout_ns, size_t *out_ready_idx,
                       const std::atomic<bool> *cancel) noexcept {
  if (!items || count == 0u || count > kMaxWaitAnyChannels) {
    return UMX_ERR_INVALID;
  }
  for (size_t i = 0; i < count; ++i) {
    if (!items[i].hot || !items[i].pred) {
      return UMX_ERR_INVALID;
    }
  }

  // Fast single-channel path: delegate directly to WaitChannelBell.
  if (count == 1u) {
    WakeOptions opts{};
    opts.shared = items[0].shared;
    const umx_err err = WaitChannelBell(items[0].hot, items[0].pred,
                                        items[0].ctx, timeout_ns, opts, cancel);
    if (err == UMX_OK && out_ready_idx) {
      *out_ready_idx = 0u;
    }
    return err;
  }

  if (cancel && cancel->load(std::memory_order_acquire)) {
    return UMX_ERR_CANCELED;
  }
  if (CheckAnyReady(items, count, out_ready_idx)) {
    return UMX_OK;
  }
  if (timeout_ns == 0) {
    return UMX_ERR_TIMEOUT;
  }

  const bool infinite = (timeout_ns < 0);
  const uint64_t start_ns = infinite ? 0u : pal::MonotonicTimeNs();
  const uint64_t deadline_ns =
      infinite ? 0u : (start_ns + static_cast<uint64_t>(timeout_ns));

  // Brief adaptive spin before kernel park.
  for (uint32_t spin = 0; spin < 32u; ++spin) {
    pal::CpuRelax();
    if (CheckAnyReady(items, count, out_ready_idx)) {
      return UMX_OK;
    }
    if (cancel && cancel->load(std::memory_order_acquire)) {
      return UMX_ERR_CANCELED;
    }
  }
  if (!infinite && pal::MonotonicTimeNs() >= deadline_ns) {
    return CheckAnyReady(items, count, out_ready_idx) ? UMX_OK
                                                      : UMX_ERR_TIMEOUT;
  }

#if defined(UMX_HAS_LINUX_FUTEX_WAITV)
  if (WakeSupportsNativeWaitv()) {
    MultiWaiterGuard guard(items, count, nullptr);
    struct futex_waitv waitv[kMaxWaitAnyChannels];
    for (;;) {
      for (size_t i = 0; i < count; ++i) {
        waitv[i].val = items[i].hot->bell.load(std::memory_order_seq_cst);
        waitv[i].uaddr = reinterpret_cast<uintptr_t>(&items[i].hot->bell);
        waitv[i].flags =
            FUTEX_32 | (items[i].shared ? 0u : static_cast<uint32_t>(FUTEX_PRIVATE_FLAG));
        waitv[i].__reserved = 0u;
      }
      if (CheckAnyReady(items, count, out_ready_idx)) {
        return UMX_OK;
      }
      if (cancel && cancel->load(std::memory_order_acquire)) {
        return UMX_ERR_CANCELED;
      }

      struct timespec abs_ts {};
      const struct timespec *ts_ptr = nullptr;
      if (!infinite) {
        const uint64_t now_ns = pal::MonotonicTimeNs();
        if (now_ns >= deadline_ns) {
          return CheckAnyReady(items, count, out_ready_idx) ? UMX_OK
                                                            : UMX_ERR_TIMEOUT;
        }
        uint64_t rem_ns = deadline_ns - now_ns;
        if (pal::HasClockHook() && rem_ns > kSimClockSliceNs) {
          rem_ns = kSimClockSliceNs;
        }
        abs_ts = RealMonotonicDeadlineTs(rem_ns);
        ts_ptr = &abs_ts;
      }

      const long rc = ::syscall(SYS_futex_waitv, waitv,
                                static_cast<unsigned int>(count), 0u, ts_ptr,
                                CLOCK_MONOTONIC);
      if (rc < 0) {
        const int e = errno;
        if (e == EINTR) {
          return UMX_ERR_CANCELED;
        }
        if (e == ETIMEDOUT && !infinite) {
          if (CheckAnyReady(items, count, out_ready_idx)) {
            return UMX_OK;
          }
          if (!pal::HasClockHook() || pal::MonotonicTimeNs() >= deadline_ns) {
            return UMX_ERR_TIMEOUT;
          }
        }
      }
    }
  }
#endif

  // Portable fallback:
  // - Pure intra-process (RTOS / non-SHM / Scope::kProcess): zero-polling CondVar hub.
  // - Multi-SHM on platforms without futex_waitv (e.g. macOS): adaptive micro-sleep
  //   (respects EINTR & zero hidden threads).
  bool any_cross_proc = false;
#if UMX_ENABLE_SHM
  for (size_t i = 0; i < count; ++i) {
    if (items[i].shared) {
      any_cross_proc = true;
      break;
    }
  }
#endif

  if (!any_cross_proc) {
    AnyWaiterNode waiter_node{};
    MultiWaiterGuard guard(items, count, &waiter_node);
    AnyWakeRegistry &reg = g_intra_wake.AnyReg();
    for (;;) {
      if (CheckAnyReady(items, count, out_ready_idx)) {
        return UMX_OK;
      }
      if (cancel && cancel->load(std::memory_order_acquire)) {
        return UMX_ERR_CANCELED;
      }

      pal::LockGuard<pal::Mutex> lk(reg.mu);
      // Re-check once under lock before sleeping in case a notification arrived
      // before we acquired `reg.mu`.
      auto woke = [&]() noexcept {
        return waiter_node.signaled ||
               (cancel && cancel->load(std::memory_order_acquire));
      };
      if (woke()) {
        waiter_node.signaled = false;
        continue;
      }
      if (infinite) {
        waiter_node.cv.Wait(reg.mu, woke);
        waiter_node.signaled = false;
      } else {
        const uint64_t now_ns = pal::MonotonicTimeNs();
        if (now_ns >= deadline_ns) {
          return CheckAnyReady(items, count, out_ready_idx) ? UMX_OK
                                                            : UMX_ERR_TIMEOUT;
        }
        const uint64_t rem_ns = deadline_ns - now_ns;
        const bool ok = waiter_node.cv.WaitForNs(reg.mu, rem_ns, woke);
        waiter_node.signaled = false;
        if (!ok && pal::MonotonicTimeNs() >= deadline_ns) {
          return CheckAnyReady(items, count, out_ready_idx) ? UMX_OK
                                                            : UMX_ERR_TIMEOUT;
        }
      }
    }
  }

#if UMX_ENABLE_SHM
  // Cross-process multi-SHM fallback (macOS / Linux < 5.16): zero hidden threads,
  // adaptive micro-sleep (100 us .. 1 ms) with EINTR signal responsiveness.
  MultiWaiterGuard guard(items, count, nullptr);
  uint64_t backoff_ns = 100ULL * 1000ULL;  // 100 us
  constexpr uint64_t kMaxBackoffNs = 1ULL * pal::kNsPerMs;
  for (;;) {
    if (CheckAnyReady(items, count, out_ready_idx)) {
      return UMX_OK;
    }
    if (cancel && cancel->load(std::memory_order_acquire)) {
      return UMX_ERR_CANCELED;
    }
    uint64_t sleep_ns = backoff_ns;
    if (!infinite) {
      const uint64_t now_ns = pal::MonotonicTimeNs();
      if (now_ns >= deadline_ns) {
        return CheckAnyReady(items, count, out_ready_idx) ? UMX_OK
                                                          : UMX_ERR_TIMEOUT;
      }
      const uint64_t rem_ns = deadline_ns - now_ns;
      if (rem_ns < sleep_ns) {
        sleep_ns = rem_ns;
      }
    }
    struct timespec req {};
    req.tv_sec = static_cast<time_t>(sleep_ns / pal::kNsPerSec);
    req.tv_nsec = static_cast<long>(sleep_ns % pal::kNsPerSec);
    if (::nanosleep(&req, nullptr) == -1 && errno == EINTR) {
      return UMX_ERR_CANCELED;
    }
    if (backoff_ns < kMaxBackoffNs) {
      backoff_ns *= 2u;
      if (backoff_ns > kMaxBackoffNs) {
        backoff_ns = kMaxBackoffNs;
      }
    }
  }
#else
  return UMX_ERR_UNSUPPORTED;
#endif
}

}  // namespace umx
