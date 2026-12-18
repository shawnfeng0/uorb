# AGENT.md — AI Engineering Notes for uORB

This document captures critical constraints, gotchas, and design decisions
that are not obvious from reading the code alone. Read this before making
changes.

## 1. Architecture

Two cleanly layered libraries:

```
uorb (pub/sub + EventLoop/AsyncDispatcher) — src/, include/uorb/
  └── depends on uevent (generic event/wait primitive) — components/uevent/
```

- **uevent**: Generic event/wait primitive (poll sources, timers, wait for readiness). Zero dependency on uorb; zero threads. Can be used standalone.
- **uorb**: Topic-based publish/subscribe built directly on `uevent::EventSource`. Spawns zero implicit threads and exposes **no raw synchronous callback hooks** (`ReceiverLocal` inherits `uevent::EventSource` directly and is exposed as a borrowed view via `orb_sub_event_source()`). C++ callback dispatch is provided via `uorb::EventLoop` (user-driven, zero threads) and `uorb::AsyncDispatcher` (explicit `Start()` worker thread).

The C API surface lives in headers: `include/uorb/uorb.h` and `components/uevent/include/uevent/uevent.h`.

## 2. Build System

- **C++14** required (`CMAKE_CXX_STANDARD 14`, no extensions).
- **CMake 3.5** minimum (do not use newer-only syntax).
- **pthread** is the only threading dependency.
- Tests use GoogleTest (fetched via CMake FetchContent).
- Build with: `cmake -DBUILD_TESTS=ON ...`

## 3. RTOS Constraints

This codebase targets embedded/RTOS platforms. The following are
**forbidden** because they are unavailable or unreliable on RTOS:

- `std::mutex`, `std::lock_guard`, `std::unique_lock` — use `base::Mutex`
  / `base::LockGuard` / `base::UniqueLock` (wrappers around
  `pthread_mutex_t`), or raw `pthread_mutex_t` directly.
- `std::this_thread::yield()`, `std::this_thread::sleep_for()` — use
  `sched_yield()` or condition variable waits.
- `std::condition_variable` — use `base::ConditionVariable`
  (wraps `pthread_cond_t`).
- `std::shared_ptr`, `std::function` — use raw pointers and function
  pointers.
- `thread_local` — use `pthread_key_t` (`pthread_getspecific` /
  `pthread_setspecific`) with stack-allocated state so RTOS toolchains
  without C++11 TLS runtime support work cleanly.

The two internal mutex headers (one per library) both wrap `pthread_mutex_t` with `UORB_ENABLE_PI_MUTEX` (defaults to `1` on `__NuttX__`, `0` on desktop POSIX for zero-cost `PTHREAD_MUTEX_INITIALIZER`, and opt-in `-DUORB_ENABLE_PI_MUTEX=1` on real-time Linux `PREEMPT_RT`; `InitMutexPI` falls back gracefully on Zephyr / Darwin condvar pairings).

## 4. Per-Library Base Headers (`base/` vs `uevent_base/`)

Each library keeps its own private synchronization helpers under distinct include prefixes so test targets putting both `src/` and `components/uevent/src/` on the include path never collide:

- `src/base/` — namespace `uorb::base` (`#include "base/mutex.h"`, `"base/allocator.h"`)
- `components/uevent/src/uevent_base/` — namespace `uevent::base`
  (`#include "uevent_base/mutex.h"`, `"uevent_base/condition_variable.h"`)

`uevent_source.h` (public header) keeps raw `pthread_mutex_t` directly via `<pthread.h>` (using `PTHREAD_MUTEX_INITIALIZER` inline when `UORB_ENABLE_PI_MUTEX == 0`, and out-of-line `InitMutexPI` in `uevent_source.cc` when enabled) so public headers never depend on private `uevent_base/` headers.

## 5. Lock Ordering

### DeviceNode (uorb core)

```
DeviceMaster::lock_  (cold node creation only — single contiguous DeviceNode + trailing ring allocation)
DeviceNode::Publish:
  1. Publish() (lock-free Try-CAS on 32-bit ctrl_; returns ORB_ERR_BUSY on concurrent write collision)
  2. g_wait_stripes[] (PI) → EventSource::notify_mu_ (PI) → EventPoll::mu_ (PI; O(1) wakeup only; NO user code)
Publish() / Copy() / RearmWaiter() → 100% lock-free (0 allocation locks; 0 runtime allocations; never acquire g_wait_stripes[] except Publish edge wakeup)
```

- `DeviceNode` (`32 B` on x86_64 / `20 B` on 32-bit MCU with default `UORB_ENABLE_PUBLISH_TIMESTAMP=0`; `40 B` / `28 B` with `-DUORB_ENABLE_PUBLISH_TIMESTAMP=1`) and its trailing ring buffer (`offset == sizeof(DeviceNode)`) are allocated in a **single contiguous allocation** inside `DeviceMaster::CreateNodeLocked()`. `DeviceNode` packs `subscriber_count`, `publisher_count`, and `state_flags` into one 32-bit atomic `packed_meta_`, reads `o_size`/`o_queue_size` from `meta_`, owns zero secondary heap allocations (`~DeviceNode() = default;`), and uses no `g_alloc_lock`.
- `orb_metadata` (`40 B` on x86_64 / `24 B` on 32-bit MCU) and `__orb_<name>` pointers live 100% in Flash `.rodata`, while each topic owns a single mutable `.bss` node pointer slot (`o_node`: `4 B` on 32-bit MCU / `8 B` on 64-bit; 1:1 topic-to-`DeviceNode` mapping with no multi-instance indexing).
- `Publish()` is **100% lock-free** on the data path (Try-CAS `WRITING_BIT` on 32-bit `ctrl_`, returning `ORB_ERR_BUSY` if another writer is mid-publish; zero allocation branches). `Copy()` is **100% lock-free**:
  - `queue_size == 1` (`STATE_PP`): 2-slot ping-pong controlled by `ctrl_` (`[30b gen | WRITING | active_idx]`) using plain `memcpy` in non-TSan builds (4-byte word atomics under TSan).
  - `queue_size >= 2` (`Queue`): exact non-power-of-two ring (`queue_size` slots, **0 B per-slot metadata**, on-demand `gen_mod` modulo arithmetic when non-pow2) governed by `ctrl_` (`[31b commit_gen | WRITING]`) with global dual-watermark preemption skip and plain `memcpy` in non-TSan builds.
  - 32-bit targets avoid 64-bit atomics (`last_publish_time_us_` uses `kTsUpdatingBit` in bit 31 of `last_pub_time_hi_`, or compiles out completely with `-DUORB_ENABLE_PUBLISH_TIMESTAMP=0`); verified by `scripts/check_mcu_gates.sh`.
- `DeviceMaster::lock_` and global waiter stripe locks `g_wait_stripes[]` are **NEVER held simultaneously**.
- `uorb` exposes **no raw synchronous user callback hook**: `DeviceNode::NotifyWaiters()`
  clears the bit-0 `ARMED` flag in `waiters_head_` under `g_wait_stripes[]` and calls
  `EventSource::notify_waiters()` on bound subscribers (which never invokes user code,
  never re-enters `DeviceNode`, and obeys `g_wait_stripes[] → notify_mu_ → EventPoll::mu_`).
- All user callbacks execute asynchronously off the publisher path via
  `uorb::EventLoop` (`<uorb/event_loop.h>`, caller thread) or
  `uorb::AsyncDispatcher` (`<uorb/async_dispatcher.h>`, dedicated worker thread)
  with zero uORB locks held.

### AsyncDispatcher (`<uorb/async_dispatcher.h>`)

```
AsyncDispatcher::mu_  →  EventSource::notify_mu_ / g_wait_stripes[] / EventPoll::mu_  (Subscribe)
WorkerLoop: EventPoll::mu_ (released) → AsyncDispatcher::mu_ (released) → user callback (NO locks held)
```

### EventPoll (uevent)

```
notify_mu_  →  EventPoll::mu_   (notify_waiters calls NotifyReady)
```

- `Remove()` releases `mu_` before calling `ClearWakeup()` (which acquires
  `notify_mu_`). This avoids AB-BA deadlock.
- `ClearWakeup()` must be called **outside** `EventPoll::mu_`.
- `EventPoll::WaitImpl()` invokes `s->Rearm()` inside `mu_` when re-checking non-ready dequeued sources or before entering the idle `cv_.wait`; `ReceiverLocal::Rearm()` calls `DeviceNode::RearmWaiter()`, which is strictly lock-free (`signaled.store(0)` + `waiters_head_.fetch_or(ARMED, seq_cst)`).

## 6. EventPoll Destruction Race (Critical)

**Problem**: A publisher thread calls `notify_waiters()` which loads
`wakeup_` (an `EventPoll*`). If the main thread destroys the EventPoll
concurrently, the publisher dereferences freed memory.

**Fix**: `notify_mu_` (a `pthread_mutex_t` on `EventSource`) serializes
`notify_waiters()` and `ClearWakeup()`:

1. `notify_waiters()`: acquires `notify_mu_`, loads `wakeup_`, calls
   `NotifyReady()`, releases `notify_mu_`.
2. `ClearWakeup()`: acquires `notify_mu_`, sets `wakeup_` to nullptr,
   releases `notify_mu_`.

When `ClearWakeup()` returns, no `notify_waiters()` call is in flight,
so the EventPoll can be safely freed. `ClearWakeup()` is called from
`RemoveWakeup()` which is called from `~EventPoll()` and `Remove()`.

`Remove()` does a two-phase cleanup: remove from lists under `mu_`,
call `ClearWakeup()` outside `mu_`, then re-check `ready_queue_` under
`mu_` (to clean entries from a racing `NotifyReady`).

## 7. Event Notification Model (No Raw Sync Callbacks)

`uorb` intentionally exposes **no raw synchronous callback registration API**.
Instead, every `orb_sub_t` (`ReceiverLocal`) directly inherits
`uevent::EventSource` and exposes a zero-allocation borrowed view:

```c
uevent_source_t orb_sub_event_source(orb_sub_t sub);
```

- Callers add this source to a `uevent_t` loop via `uevent_add()` and remove it
  via `uevent_remove()` before calling `orb_sub_destroy()`.
- `ReceiverLocal::is_owned_by_uevent()` returns `false`, so accidentally calling
  `uevent_source_destroy()` on a borrowed subscriber source is a safe no-op.
- C++ callers use `uorb::EventLoop` (`<uorb/event_loop.h>`, user-driven thread)
  or `uorb::AsyncDispatcher` (`<uorb/async_dispatcher.h>`, explicit worker
  thread) for type-safe callbacks.

### Internal flow

```
Publish(data)
  → lock-free Try-CAS WRITING_BIT on ctrl_ (ORB_ERR_BUSY if colliding); write slot; commit ctrl_ (seq_cst)
  → if (waiters_head_.load(seq_cst) & ARMED) (Dekker fast-path):
      NotifyWaiters():
        lock g_wait_stripes[node] (PI)
        atomically clear ARMED bit; for each bound entry with signaled 0→1:
          entry.source->notify_waiters()
        unlock g_wait_stripes[node]
Consumer Copy()
  → lock-free Copy()
  → if registered & signaled != 0: lock-free RearmWaiter() + check updates_available()
```

## 8. DeviceNode Lifecycle

DeviceNodes are **persistent**: once created by the first publisher or
subscriber, they live for the lifetime of the process. This is
intentional for embedded use cases where topics are statically defined.
Subscribers can subscribe before any publisher exists.

## 9. Opaque Handle Pattern

All public C API handles use the struct-with-void-pointer pattern:

```c
typedef struct { void* _handle; } orb_pub_t;
typedef struct { void* _handle; } orb_sub_t;
typedef struct { void* _handle; } uevent_t;
typedef struct { void* _handle; } uevent_source_t;
```

This avoids ABI issues and allows C callers to stack-allocate handles.
Initializers (`ORB_PUB_INITIALIZER`, etc.) zero-initialize the
handle. Functions check `_handle != NULL` before use.

## 10. Error Codes

`orb_err` values are **negative** for errors, zero for success. Do not
map them to `errno` values. Callers test with `err != ORB_OK` or
`err < 0`.

## 11. Testing

- GoogleTest for unit and integration tests.
- **Valgrind is not available on Apple Silicon (arm64 macOS)**. Use:
  - AddressSanitizer (ASan): `cmake -DCMAKE_BUILD_TYPE=Debug \
    -DCMAKE_CXX_FLAGS="-fsanitize=address -fno-omit-frame-pointer" \
    -DCMAKE_EXE_LINKER_FLAGS="-fsanitize=address" ...`
  - macOS `leaks` tool: `leaks --atExit -- ./test_binary`
  - ThreadSanitizer (TSan): same pattern with `-fsanitize=thread`
- Tests live in `tests/` (uorb core, event source integration, EventLoop,
  AsyncDispatcher, EventPoll internals) and `components/uevent/tests/`
  (`uevent_test.cc`, `condition_variable_test.cc`), and are built into a single
  unified test executable `uorb_test` (run via `ctest` or `./build/tests/uorb_test`).
- Always call `uevent_remove()` on a subscriber's borrowed event source before
  calling `orb_sub_destroy()`.

## 12. Common Pitfalls

1. **Forgetting to destroy handles**: Every `*_create` must be paired
   with `*_destroy`. For uevent sources, `uevent_remove()` must be
   called before `uevent_source_destroy()` (or `orb_sub_destroy()` for
   borrowed subscriber sources).

2. **Do not include private `uevent_base/` headers from public headers**:
   Public headers like `uevent_source.h` must use raw `pthread_mutex_t`
   via `<pthread.h>` rather than private `uevent_base/mutex.h`.

3. **Using std primitives**: See RTOS constraints above. Always use
   `base::` wrappers or raw pthread.

4. **Do not expose raw synchronous publish callbacks in `uorb`**: Keeping
   `uorb` strictly event-source based (`EventSource::notify_waiters()`) prevents
   user-code reentrancy, AB-BA deadlocks, and publisher stalls by construction.
   All user callbacks go through `uorb::EventLoop` or `uorb::AsyncDispatcher`.

5. **ClearWakeup inside mu_**: Never call `ClearWakeup()` while holding
   `EventPoll::mu_`. It internally calls `notify_waiters()` which
   calls `NotifyReady()` which acquires `mu_` — AB-BA deadlock.

6. **Redundant .load() under lock**: When reading an atomic variable
   that is only modified under the same lock, use the operator directly
   (e.g., `generation_` not `generation_.load()`) to avoid implying
   the value might change externally.
