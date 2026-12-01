# UMX Architecture (v0.1)

This document summarizes the layered component layout of **UMX (µ Message eXchange)** as implemented in v0.1. For full design rationale and roadmap, see [docs/umx_design.md](docs/umx_design.md).

## Four-Layer Architecture

```text
+----------------------------------------------------------------------+
| L3+  Convenience Facade (opt-in, zero cost when unused)              |
|      include/umx/easy.h · src/core/easy_runtime.cc                   |
|      umx::Publish / Read / WaitRead / Subscribe (SubscriptionGuard)  |
+----------------------------------------------------------------------+
| L3   Communication Patterns (C++14 + Pure C11 ABI)                   |
|      include/umx/{topic.h, node.h, event_loop.h, umx_c.h}            |
|      src/core/{node.cc, event_loop.cc} · src/api/umx_c.cc            |
|      Node · Topic<T> / TopicGroup<T> · BytesTopic · Codec<T>         |
|      Publisher/Subscriber · BytesPub/Sub · RawPub/Sub                |
|      EventLoop (0-thread 3-in-1) · AsyncDispatcher (explicit thread) |
+----------------------------------------------------------------------+
| L2   Unified Lock-Free Channel Engine (100% same code in-proc & SHM) |
|      include/umx/{channel_header.h, inline_ring.h, zero_copy_ring.h} |
|      src/core/{inline_ring.cc, zero_copy_ring.cc}                    |
|      Mode A: InlineRing   (32B SampleHeader + SeqLock fixed POD)     |
|      Mode B: ZeroCopyRing (64B desc ring + zero-hole ByteArena +     |
|                            Shrink-on-Send + HeldTable crash recovery)|
+----------------------------------------------------------------------+
| L1   Memory, Wakeup & Liveness Primitives                            |
|      components/umx_pal/  (Mutex, CondVar, Thread, Clock, Allocator) |
|      include/umx/{types.h, region.h, wake.h}                         |
|      src/core/{types.cc, region.cc, wake.cc} · src/shm/shm_region.cc |
|      StaticRegion | HeapRegion | ShmRegion (UMX_ENABLE_SHM=ON/OFF)   |
|      ChannelWake (Eventcount + futex/futex_waitv / os_sync / RTOS)   |
+----------------------------------------------------------------------+
| L0   Standalone Event Loop Primitive                                 |
|      components/umx_ev/ (zero dependency on umx, built on umx_pal)   |
+----------------------------------------------------------------------+
```

## Module Breakdown

### L0: `umx_ev` (`components/umx_ev/`)
- Generic zero-thread event polling and monotonic timer engine built strictly on `umx_pal`.
- Standalone usable with zero dependency on `umx`.

### L1: `umx_pal`, `MemoryRegion`, and `ChannelWake`
- **`umx_pal`** (`components/umx_pal/`): Portable POSIX backend (`pal_posix.cc`) restricted to `<pthread.h>`, `<sched.h>`, `<stdlib.h>`, `<string.h>`, `<time.h>`. Runs unmodified across Linux, macOS, Zephyr (`CONFIG_POSIX_API`), and Apache NuttX. Provides pluggable monotonic clock (`SetClockHook`) and pluggable allocator (`SetAllocator`).
- **`MemoryRegion`** (`region.h`, `region.cc`, `shm_region.cc`):
  - `StaticRegion`: Caller-owned zero-heap static buffer for MCU/RTOS.
  - `HeapRegion`: 64B-aligned heap segment via `umx::pal::AllocAligned`.
  - `ShmRegion` (`UMX_ENABLE_SHM=1`): Named-file `mmap(MAP_SHARED)` with `flock(LOCK_EX -> LOCK_SH)` daemonless liveness, abandoned segment takeover with `epoch` bump, and physical page preallocation (`posix_fallocate` / `F_PREALLOCATE`) against `SIGBUS`.
- **`ChannelWake`** (`wake.h`, `wake.cc`):
  - Vyukov `Eventcount` zero-RMW notify fast path when `waiters == 0`.
  - Linux `futex(FUTEX_WAIT_BITSET/WAKE)` + Linux 5.16+ native `SYS_futex_waitv` for zero-thread multi-channel waiting.
  - macOS `<os/os_sync_wait_on_address.h>` (`OS_SYNC_WAIT_ON_ADDRESS_SHARED`).
  - MCU/RTOS (`UMX_ENABLE_SHM=0`) zero-heap striped `umx::pal::Mutex`/`CondVar` buckets.

### L2: Unified Lock-Free Channels (`InlineRing` & `ZeroCopyRing`)
- **Immutable Contract Header + 128B-Isolated Hot Header** (`channel_header.h`): Prevents false sharing on both 64B (x86/ARM) and 128B (Apple Silicon) cache lines. Strictly 32-bit lock-free atomics for ARMv7-M (Cortex-M3) compatibility.
- **`InlineRing`**: Fixed-size SeqLock ring with `physical_slots = 2 * queue_depth`, zero-copy `InlineLoan`, MPMC `fetch_add` reservation, `OverwriteOldest` / `RejectNew`, `TransientLocal` / `Volatile`, and deterministic `ESRCH` `writer_pid` `SIGKILL` recovery.
- **`ZeroCopyRing`**: Contiguous circular `ByteArena` eliminating fixed-tier memory holes. Uses adaptive granule packing `(head_granule_19b << 13) | prod_seq_13b` in a single 32-bit atomic CAS, Shrink-on-Send tail reclamation, 1-writer N-reader `SampleView` leases, zero-trust SHM offset/bounds checks, and per-endpoint `HeldTable` `SIGKILL` reclamation.

### L3 & L3+: `Node`, `EventLoop`, `umx_c`, and `easy.h`
- **`Node`** (`topic.h`, `node.h`, `node.cc`): Domain-isolated endpoint factory (`Scope::kProcess`, `kMachine`, `kExportable`), `Topic<T>` / `TopicGroup<T>`, `BytesTopic` / `Codec<T>`, type-erased `RawPublisher` / `RawSubscriber`, `RegisterStaticInline` / `RegisterStaticZeroCopy`, and deadlock-free prefix-boundary `ListTopics`.
- **`EventLoop` & `AsyncDispatcher`** (`event_loop.h`, `event_loop.cc`): Zero-thread three-in-one scheduler (`OnData`, `OnDataWithDeadline`, phase-aligned `AddPeriodic`) using `WaitAnyChannel` + an embedded `ChannelHotHeader` wakeup bell for instant `Stop()` and dynamic `Add`/`Remove`. External `Remove()` synchronously waits for any in-flight callback/wait to finish.
- **Pure C11 ABI** (`umx_c.h`, `umx_c.cc`): Complete opaque-handle C11 interface backed by `umx::pal::New`/`Delete`.
- **`easy.h`** (`easy.h`, `easy_runtime.cc`): Separate archive object pulled in only when used; `Publish`/`Read`/`WaitRead` spawn zero threads, while `Subscribe` lazily starts one shared `AsyncDispatcher` returning a lifetime-safe RAII `SubscriptionGuard`.
