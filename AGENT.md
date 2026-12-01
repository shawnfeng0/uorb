# AGENT.md — AI & Engineering Notes for UMX (v0.1+)

Critical constraints, invariants, and verification workflows for the `next` branch of UMX. Read before modifying core code.

## 1. Hard Engineering Rules (Non-Negotiable)

1. **C++14 + Pure C11 ABI**: Core libraries compile with `-std=c++14 -fno-exceptions -fno-rtti -Wall -Wextra` with **zero warnings**. `<umx/umx_c.h>` and `<umx/types.h>` must remain valid pure C11 (`-std=c11 -Wall -Wextra -Werror`).
2. **Zero STL Containers in Library Code**: Do NOT use `std::vector`, `std::string`, `std::map`, `std::function`, `<chrono>`, `<iostream>`, or `printf` inside `components/`, `include/`, or `src/`. Use fixed char buffers, intrusive lists, `uint64_t` monotonic nanoseconds, `umx::pal::New`/`Delete`, and `umx::detail::Callback`.
3. **Zero OS Headers in L2/L3**: Never `#include <pthread.h>`, `<sys/mman.h>`, `<unistd.h>`, or `<sys/file.h>` in L2/L3 core code (`inline_ring`, `zero_copy_ring`, `node`, `event_loop`, `easy_runtime`, `umx_c`). All OS threading/clock/mutex/condvar calls go through `components/umx_pal/`; all SHM/futex/os_sync calls stay guarded by `#if UMX_ENABLE_SHM` in `src/shm/` and `src/core/wake.cc`.
4. **32-Bit Atomics Only in Shared Ring State**: Cortex-M3 (`ARMv7-M`) has no lock-free 64-bit atomics. Never add `std::atomic<uint64_t>` in `channel_header.h`, `inline_ring`, `zero_copy_ring`, `wake`, or `event_loop`.
5. **RTOS Static Init Safety**: Do NOT use function-local statics (`__cxa_guard`) or global C++ destructors (`-fno-use-cxa-atexit` on NuttX). Use `std::atomic<uint32_t> init_state` + aligned raw byte storage + placement `::new` (see `src/core/wake.cc`, `src/core/node.cc`, `src/core/easy_runtime.cc`).
6. **C++14 Function Pointer Rule**: Do NOT put `noexcept` inside function-pointer type aliases (`using Fn = void (*)(void *);`, NOT `void (*)(void *) noexcept`).
7. **Zero Implicit Threads**: `umx_pal`, `umx_ev`, `InlineRing`, `ZeroCopyRing`, `Node`, and `EventLoop` must NEVER spawn hidden threads. Only `AsyncDispatcher::Start()` (and `umx::Subscribe` in `easy.h`) starts a thread.
8. **RTOS Stack Budget**: Zephyr `qemu_cortex_m3` uses `CONFIG_MAIN_STACK_SIZE=2048` and `CONFIG_DYNAMIC_THREAD_STACK_SIZE=1536`. Keep stack frames small under `UMX_ENABLE_SHM=0` (e.g., `kMaxEventLoopWaitItems = 16` when `SHM=0`, `#if UMX_ENABLE_SHM` around 256B SHM path arrays in `Node` / `ChannelBacking`).

## 2. Concurrency & Memory-Ordering Gotchas

- **InlineRing SeqLock on ARM64**: Writers must transition `slot_tag` to `kSlotWriting` with `exchange(..., acq_rel)` (not `store(release)`) so payload writes cannot hoist above `kSlotWriting`.
- **Dekker Barrier under Clang TSan**: Clang 18 `-fsanitize=thread` warns `-Wtsan` on `std::atomic_thread_fence`. Pair `published_count.fetch_add(1, seq_cst)` / `wakeup_gen_.fetch_add(1, seq_cst)` with `waiters.load(seq_cst)` (gating extra `atomic_thread_fence` with `#if !defined(UMX_TSAN_ACTIVE)`).
- **ZeroCopyRing Discarded Slot Recycling**: `ZeroCopyLoan::Discard()` immediately calls `TryAdvanceRelease()`, which can recycle `desc->slot_seq` from `s` to `s + phys_slots` before a reader observes `kSlotDiscarded`. Both `HasData()` and `TryTakeView()` check `SeqAfter(desc->slot_seq, desired)` to skip already-recycled discarded slots without false drops.
- **Zero-Trust SHM Bounds**: Always validate `payload_offset`, `capacity`, `actual_len`, `queue_depth`, and `physical_slots` from SHM headers before dereferencing.
- **EventLoop External `Remove()`**: External threads calling `EventLoop::Remove(h)` must wait until both `!entry->in_dispatch` and any concurrent `WaitAnyChannel` round (`wait_epoch_`) referencing that entry has exited, ensuring `SubscriptionGuard` teardown is 100% UAF-free. Re-entrant `Remove()` from the loop thread itself marks `pending_delete` and defers deletion until callback return (zero deadlock).
- **macOS `os_sync_wait_on_address`**: `os_sync_wait_on_address_with_timeout` takes **relative** nanoseconds and returns `EINVAL` if `timeout_ns == 0`. Always match `OS_SYNC_WAIT_ON_ADDRESS_SHARED` and `OS_SYNC_WAKE_BY_ADDRESS_SHARED`.

## 3. Build & Cross-Platform Verification Matrix

- **Linux (`linux-dev` VM, preferred for test execution)**:
  - Clang-18 ASan + LSan (`~/build/v01-asan`): `ctest` (`umx_test` + pure C11 `umx_c_test`) + examples
  - Clang-18 TSan (`~/build/v01-tsan`): `ctest` + repeat concurrency stress tests
  - GCC 13 MinSizeRel `UMX_ENABLE_SHM=OFF` (`~/build/v01-mcu-size`): verify zero warnings and core `.text < 20 KB`
  - GCC 13 Release (`~/build/v01-release`): run `umx_bench`
- **QEMU ARM Cortex-M3 (64 KB SRAM)**:
  - Run `bash tests/rtos/run_rtos_qemu.sh` inside `linux-dev` to build & execute the 11/11 smoke suite on both **Zephyr v3.7.0** and **Apache NuttX**.
  - Never modify `~/rtos/nuttxspace` in `linux-dev` (shared across projects; NuttX builds link out-of-tree).
- **macOS**:
  - For pure cross-platform software changes, run compile-only checks on macOS (`cmake --build build-umx-asan -j6`).
  - Only execute binaries on macOS when modifying macOS-exclusive kernel APIs (e.g., `F_PREALLOCATE`, `os_sync_wait_on_address`).
