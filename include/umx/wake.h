/**
 * @file wake.h
 * Cross-process & intra-process zero-RMW channel wakeup primitives built on
 * ChannelHotHeader::{bell, waiters}.
 *
 * Platform backends:
 *   - Linux (UMX_ENABLE_SHM=1): futex(FUTEX_WAIT_BITSET/WAKE) + Linux 5.16+
 *     zero-thread multi-channel futex_waitv
 *   - macOS (UMX_ENABLE_SHM=1): os_sync_wait_on_address / os_sync_wake_by_address_all
 *   - MCU / RTOS (UMX_ENABLE_SHM=0): zero-heap striped umx_pal::Mutex + CondVar
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <atomic>

#include <umx/channel_header.h>
#include <umx/types.h>

namespace umx {

constexpr size_t kMaxWaitAnyChannels = 128u;

struct WakeOptions {
#if UMX_ENABLE_SHM
  uint32_t spin_iters{256u};  // Short adaptive CpuRelax spin before parking (<1 us)
#else
  uint32_t spin_iters{32u};   // Fast yield on single-core MCU / RTOS
#endif
  bool shared{true};          // true for cross-process SHM; false for intra-process
};

struct WaitChannelItem {
  ChannelHotHeader *hot{nullptr};
  bool (*pred)(void *ctx){nullptr};
  void *ctx{nullptr};
  bool shared{true};
};

/// Vyukov Eventcount fast-path notification.
/// When `hot->waiters == 0`, performs ZERO atomic RMWs, ZERO cache-line writes,
/// and ZERO syscalls. Otherwise increments `hot->bell` and wakes parked waiters.
void NotifyChannel(ChannelHotHeader *hot, bool shared = true) noexcept;

/// Wait until `pred(ctx)` returns true, `timeout_ns` expires, or interrupted by
/// signal (`EINTR`) / `*cancel == true`.
///   - `timeout_ns < 0`: block indefinitely until ready or canceled
///   - `timeout_ns == 0`: non-blocking check (`UMX_OK` or `UMX_ERR_TIMEOUT`)
///   - `timeout_ns > 0`: wait up to `timeout_ns` nanoseconds
umx_err WaitChannelBell(ChannelHotHeader *hot, bool (*pred)(void *ctx),
                        void *ctx, int64_t timeout_ns,
                        const WakeOptions &opts = WakeOptions{},
                        const std::atomic<bool> *cancel = nullptr) noexcept;

/// Wait on up to `kMaxWaitAnyChannels` channels simultaneously on a single thread.
/// On Linux 5.16+, uses a single `futex_waitv` syscall with zero background threads.
/// When ready, stores the first ready item's index in `*out_ready_idx` (if non-null)
/// and returns `UMX_OK`.
umx_err WaitAnyChannel(const WaitChannelItem *items, size_t count,
                       int64_t timeout_ns, size_t *out_ready_idx = nullptr,
                       const std::atomic<bool> *cancel = nullptr) noexcept;

/// Returns true if the current platform supports native zero-thread kernel
/// vectorized multi-futex waiting (`SYS_futex_waitv` on Linux 5.16+).
bool WakeSupportsNativeWaitv() noexcept;

}  // namespace umx
