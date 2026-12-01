# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/), and this project adheres
to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [umx-v0.1.0] - 2026-12-01

Clean-slate **UMX (µ Message eXchange) v0.1.0** release on branch `next` (legacy PX4-derived `uorb` remains preserved on `main`).

### Added

- **L0/L1 Portable Base (`umx_pal`, `umx_ev`)**: Zero-virtual-function POSIX PAL (`Mutex`, `CondVar`, `Thread`, `CurrentThreadId`, `MonotonicTimeNs` + `SetClockHook`, `SetAllocator`, `CpuRelax`) supporting Linux, macOS, Zephyr (`CONFIG_POSIX_API`), and Apache NuttX; migrated `umx_ev` onto `umx_pal`.
- **L1 Unified `MemoryRegion`**: `StaticRegion` (zero-heap MCU), `HeapRegion`, and daemonless POSIX `ShmRegion` (`flock` liveness & crash takeover, `posix_fallocate` / `F_PREALLOCATE` anti-`SIGBUS`, `UMX_DOMAIN` / `UMX_SHM_DIR` isolation, `ResolveDomainDir` / `OpenExisting`).
- **L2 Lock-Free `InlineRing`**: 32-bit-atomic SeqLock ring with 32B `SampleHeader`, 128B hot-header isolation, zero-copy `InlineLoan`, `OverwriteOldest` / `RejectNew`, `TransientLocal` / `Volatile`, deterministic `ESRCH` `writer_pid` `SIGKILL` recovery, and `epoch` reconnect.
- **L2 Zero-Hole `ZeroCopyRing`**: Contiguous circular `ByteArena` with adaptive-granule single 32-bit packed CAS, **Shrink-on-Send** tail reclamation, 1-writer N-reader `SampleView` leases, zero-trust SHM bounds checks, and `HeldTable` `SIGKILL` reclamation.
- **L1/L2 `ChannelWake`**: Vyukov `Eventcount` zero-RMW notify fast path, Linux `futex` + Linux 5.16+ native `SYS_futex_waitv`, macOS `os_sync_wait_on_address`, RTOS zero-heap striped `Mutex`/`CondVar`, and `EINTR` -> `UMX_ERR_CANCELED`.
- **L3 Communication API & Pure C11 ABI**: Compile-time normalized `TypeHash<T>()`, `Topic<T>`, `TopicGroup<T>`, `BytesTopic`, `Codec<T>`, `Node`, `Publisher<T>` / `Subscriber<T>` / `Loan<T>`, `BytesPublisher` (with zero-extra-copy `PublishEncoded<T>`) / `BytesSubscriber` / `BytesView`, type-erased `RawPublisher` / `RawSubscriber`, `RegisterStaticInline` / `RegisterStaticZeroCopy`, deadlock-free `ListTopics`, and pure C11 ABI (`<umx/umx_c.h>`).
- **L3 Event Scheduling & L3+ Facade**: Zero-thread three-in-one `EventLoop` (`OnData`, `OnDataWithDeadline`, phase-aligned `AddPeriodic`), explicit single-thread `AsyncDispatcher`, and dead-strippable lazy one-line `<umx/easy.h>` (`umx::Publish`, `umx::Read`, `umx::WaitRead`, `umx::Subscribe` returning RAII `SubscriptionGuard`).
- **Verification & Benchmarks**: 106 GTest unit/integration tests (ASan/LSan + TSan), strict `-std=c11 -Wall -Wextra -Werror` C11 ABI test (`umx_c_test`), automated ARM Cortex-M3 (64 KB SRAM) QEMU smoke suites for Zephyr v3.7.0 and Apache NuttX (11/11), C++14/C11 examples, and Release latency micro-benchmark (`benchmarks/umx_bench.cc`).

## [Unreleased] (Legacy uORB on `main`)

### Added

- Add `orb_callback_ctx` union type for callback context (supports `void*`, `uint32_t`, `uint64_t`), similar to POSIX `union sigval`.
- Pass published message pointer to subscriber callbacks via `on_publish(msg, ctx)`.
- Add notification drain mechanism in `EventSource` (mutex-protected) to prevent use-after-free during `EventPoll` destruction.
- Expand test coverage with edge-case and stress tests across all components.
- Add epoll-style `uevent_data_t` user payload on `uevent_source_t` and upgrade `uorb::EventLoop` to O(1) direct pointer dispatch without `std::function` or hash map lookup.
- Add `orb_strerror()` and return `ORB_ERR_NO_ENTRY` when copying from an unpublished topic or querying a non-existent topic instance.
- Add topic durability policy (`ORB_DURABILITY_DURABLE` / `ORB_DURABILITY_VOLATILE`) in `orb_metadata`, `ORB_DEFINE`, and the `.msg` code generator (`ORB_DURABILITY` constant).
- Add C++ convenience helpers `uorb::publish<Topic>()` / `uorb::copy<Topic>()` and `Subscription::SetCallback()` / `ClearCallback()`.
- Add built-in software-triggered manual event source API (`uevent_manual_source_create/trigger/reset`).
- Add thread-safe `uorb::AsyncDispatcher` (`<uorb_uevent/async_dispatcher.h>`) running topic callbacks on a dedicated POSIX worker thread with O(1) stack depth, zero STL containers, and safe cross-thread/self `Unsubscribe()`.

### Changed

- Decouple event loop from uORB core into a standalone `uevent` component with a `uorb_uevent` bridge library.
- Remove `orb_poll`; unify on `uevent` event loop API.
- Adopt struct-with-void-handle API pattern (`orb_subscriber_t`, `uevent_t`, etc.) across uORB and uevent C APIs.
- Replace virtual dispatch with CRTP in the `Subscription` class hierarchy.
- Simplify `EventLoop` API: `Quit()` is now thread-safe and restartable.
- Use negative `orb_err` enum codes and eliminate `errno` throughout the uORB C API.
- Split `DeviceNode` into separate `data_lock_` and `callback_lock_` for finer-grained locking.
- Pass data parameter to publish notification callbacks (`notify_all` → `on_publish`).
- Replace manual lock/unlock with RAII `UniqueLock` in `EventPoll::Wait`.
- Lower CMake minimum version to 3.5 for broader platform compatibility.
- Set C++14 standard consistently across all toolchain files.
- Remove redundant `cmake_minimum_required` from subdirectory CMakeLists.
- Refresh `ARCHITECTURE.md` and getting started docs (English and Chinese) to reflect new API.
- Add O(1) lock-free `DeviceNode` lookup via `orb_metadata::instances` array.
- Make `DeviceNode` counters (`subscriber_count_`, `publisher_count_`, `initial_generation()`, `FillStatus()`) lock-free using wait-free atomics; add Dekker fast-path in `Publish()` to skip `callback_lock_` when no callbacks are registered.
- Make `DeviceNode::Copy()` 100% lock-free using per-slot 4-byte `std::atomic<uint32_t>` SeqLock tags (`physical_slots = (queue_size == 1) ? 2 : queue_size`, single allocation, zero extra slots for `queue_size >= 2`) and relaxed atomic word copies (TSan/UBSan clean, wait-free against single-core RTOS preemption, no `sched_yield()` required).
- Group `DeviceNode` member fields to isolate writer-only `data_lock_` from the lock-free `Copy()` reader block (`buffer_`, slot geometry, `generation_`) using cold callback/lifecycle fields as a zero-overhead separator.
- Dispatch `DeviceNode` publish callbacks outside `callback_lock_` via an intrusive stack cursor with per-entry `active_calls` drain, self-unregister/self-destroy detachment, and a `kMaxSyncCallbackDepth` stack-overflow circuit breaker; document the two-layer notification architecture in `ARCHITECTURE.md`.
- Switch `DeviceNode::receiver_list_` to a doubly-linked intrusive list for O(1) callback unregistration and invoke user callbacks directly without lambda indirection.
- Replace `std::list` in `EventPoll` with a zero-allocation intrusive doubly-linked list, coalesce notifications via atomic `in_ready_queue_` fast-path, only signal condition variables when waiters are blocked, and lazily fetch clocks for timeouts.
- Consolidate all unit and integration tests into a single `uorb_test` executable.
- Remove all STL containers (`std::unordered_map`, `std::unordered_set`, `std::vector`) from `uevent` using intrusive per-event timeout fields and `nothrow` ring buffer storage, enabling `-fno-exceptions -fno-rtti` builds for `uorb`, `uevent`, and `uorb_uevent`.
- Implement `uorb_uevent` bridge directly as a single-allocation `UorbEventSource` subclass to cut per-source allocations in half and remove C callback indirection.
- Rename `components/uevent/src/base/` to `uevent_base/` to eliminate include-path collisions with `src/base/`, and clean up remaining compiler and duplicate-library linker warnings.

### Fixed

- Prevent AB-BA deadlock between `DeviceNode` and `EventPoll` locks.
- Fix TSan data race in latency test.
- Fix data race on `DeviceNode` non-atomic publisher/subscriber bitfield counters and saturation underflow past 127 handles.
- Reset `EventSource::in_ready_queue_` in `~EventPoll()`, prevent stale queue entries after per-event deadline expiration, and wake blocked `Wait()` when adding an already-ready or timed source.
- Add null checks for callback, buffer, and instance parameters in C API.
- Always unregister callback on subscriber destroy (remove `if (publish_cb)` guard).
- Add thread safety documentation for `EventLoop` and subscriber callbacks.
- Fix C++17 structured bindings usage in C++14 component.
- Fix misleading lock order comment in `DeviceNode`.
- Remove redundant `generation_.load()` under `data_lock_`.
- Fix spurious space in Chinese getting started doc include path.
- Check `orb_publisher_publish()` return value in architecture example.

[Unreleased]: https://github.com/ShawnFeng0/uorb/compare/v0.5.0...HEAD

## [0.5.0] - 2026-06-04
[0.5.0]: https://github.com/ShawnFeng0/uorb/compare/v0.4.1...v0.5.0

### Added

- Add event poll and advanced C++ publish/subscribe examples.
- Expand test coverage for uORB lifecycle, event handling, concurrency, and queued sample reads.

### Changed

- Remove `orb_errno` compatibility layer; use standard `errno` throughout.
- Simplify version string generation via compile-time macro with fallback default.
- Lower CMake minimum version to 3.10 for broader platform compatibility.
- Move generated topic sources to build tree to avoid source directory pollution.
- Simplify public C API and modernize header utilities.
- Unify uORB template parameter names across wrappers.
- Strengthen CI test and release workflows; align message generation tooling.
- Refresh getting started docs and public API guidance.

### Fixed

- Set `errno` on event poll allocation failure.
- Prevent `SubscriptionInterval` time underflow.
- Synchronize uORB node access to avoid data races.
- Harden event poll/loop handling and C API allocation/ownership semantics.

## [0.4.1] - 2026-05-28
[0.4.1]: https://github.com/ShawnFeng0/uorb/compare/v0.4.0...v0.4.1

### Added

- Add EventPoll, EventLoop and blocking benchmark coverage.
- Add EventLoop-based C++ publish/subscribe example.
- Add getting started documentation and thread-safety contract notes.

### Changed

- Simplify EventPoll notifier binding and EventLoop callback dispatch.
- Reduce core object memory footprint.
- Fold simple topic definition into ORB_DEFINE.
- Align public C++ wrapper accessors with Google C++ style.
- Rename and polish EventLoop and public uORB APIs.
- Generate git version source under a dedicated build directory.

### Fixed

- Make condition variable timeout handling robust.
- Guard topic publisher and subscriber counters against overflow and underflow.

## [0.4.0] - 2025-07-15
[0.4.0]: https://github.com/ShawnFeng0/uorb/compare/v0.3.1...v0.4.0

### Changed

- Add orb_event_poll interface to achieve high performance similar to linux epoll function
- Add EventLoop class to implement the event processing paradigm of the topic + callback function
- Use intrusive linked lists to replace data structures such as std::set to reduce dependence on the C++ standard library

## [0.3.1] - 2025-06-01
[0.3.1]: https://github.com/ShawnFeng0/uorb/compare/v0.3.0...v0.3.1

### Fixed

- Improve semaphore acquisition logic based on timeout value

## [0.3.0] - 2023-06-13
[0.3.0]: https://github.com/ShawnFeng0/uorb/compare/v0.2.3...v0.3.0

### Added

- Support custom uorb listener port
- Add ORB_QUEUE_SIZE to the orb_metadata structure
- Automatically configures the queue according to the topic's metadata
- Support macos platform
  - Make ConditionVariable support macos platform
  - Add unit test for ConditionVariable
  - Remove the functional interface of the wait_until class in ConditionVariable, which is not actually a commonly used interface

### Changed

- Make the tcp listener library use the uorb::listener namespace
- ORB_ID(name) uses a global pointer variable instead of a global function
- msg_gen: Add dependent python libraries to reduce usage complexity
- compile: Simplify cmake scripts
  - Add cmake policy configuration file: cmake/policy.cmake 
  - Add CMP0135 cmake strategy to prevent warning when downloading google test library 
  - Add googletest download script: cmake/googletest.cmake
  - Add a cmake macro to get the git version: cmake/git_version.cmake

### Fixed

- topic_listener: when NDEBUG is defined, the judgment in assert will be optimized away

## [0.2.3] - 2021-10-10
[0.2.3]: https://github.com/ShawnFeng0/uorb/compare/v0.2.2...v0.2.3

### Added

- Add `orb_get_topic_status()` interface to get topics status, such as the number of publish subscribers, publish index, etc.
- [optional] Add topics tcp listener library. The tcp client (such as `netcat`) can be used outside the application to connect to the topics listener server to obtain the status of uorb's topics, especially the topic data (10HZ) can be obtained in real time.

## [0.2.2] - 2021-09-09

[0.2.2]: https://github.com/ShawnFeng0/uorb/compare/v0.2.1...v0.2.2

### Fixed

- orb_poll is invalid when using -1 time to wait (64bit system)
- An anonymous publisher alone cannot publish a message
- Make the parameters of the orb_elapsed_time_us function only use values instead of pointers
- Subscription_interval.h compile error
- To build using modern cmake syntax, only target_link_libraries(xxx uorb) is required, and the header file path is no
  longer required.
- The number of publishers is incorrect
- When the queue length is 1, the subscriber index is not updated to the latest in time

### Added

- Add time constant literals (_s, _ms, _us)
- Add MIT license

### Removed

- Delete unused file: base/semaphore.h

## [0.2.1] - 2021-02-28

[0.2.1]: https://github.com/ShawnFeng0/uorb/compare/v0.2.0...v0.2.1

### Fixed

- Crash when orb_poll was used for multiple subscriptions

## [0.2.0] - 2021-02-28

[0.2.0]: https://github.com/ShawnFeng0/uorb/compare/v0.1.0...v0.2.0

### Added

- Add interfaces for anonymously publishing and copying topic data
- Add Chinese version of README
- Add DeviceNode::publisher_count_ statistics
- uORB::Publication*: template parameter automatically obtains the queue size according to the type

## [0.1.0] - 2020-10-9

[0.1.0]: https://github.com/ShawnFeng0/uorb/releases/tag/v0.1.0
