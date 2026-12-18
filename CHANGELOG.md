# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/), and this project adheres
to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added

- Add variable-length byte-stream topics (`ORB_DECLARE_BYTES` / `ORB_DEFINE_BYTES`, `orb_meta_is_bytes()`, `orb_meta_bytes_capacity()`, `ORB_ERR_SIZE`) backed by a lock-free overwrite BipBuffer ring (`4 B` frame header + wrap `SKIP`, 0 B overhead on fixed-size `DeviceNode` and `ReceiverLocal`).
- Add byte-stream C API (`orb_pub_publish_bytes*`, `orb_sub_copy_bytes*`, writer-side zero-copy `orb_pub_loan_bytes` / `orb_pub_loan_send` tail shrink / `orb_pub_loan_cancel`), C++14 RAII wrappers (`<uorb/bytes.h>`: `BytesLoan`, `BytesPublication`, `BytesSubscription`), `EventLoop::SubscribeBytes()`, `AsyncDispatcher::SubscribeBytes()` / `SubscribeBytesScoped()`, and runnable example `examples/cpp_pub_sub/cpp_bytes_stream.cc`.
- Add topic durability policy (`ORB_DURABILITY_DURABLE` / `ORB_DURABILITY_VOLATILE`) in `orb_metadata`, `ORB_DEFINE`, `ORB_DEFINE_BYTES`, and `.msg` generator (`ORB_DURABILITY`).
- Add pluggable RTOS custom allocator hooks (`orb_set_allocator()`, `uevent_set_allocator()`) covering `DeviceNode`, ring buffers, subscribers, `EventPoll`, `EventLoop`, and `AsyncDispatcher`, plus `orb_topic_preallocate()` for zero-heap hot paths.
- Add standalone `uevent` manual-trigger and one-shot/periodic timer sources (`uevent_manual_source_*`, `uevent_timer_source_create`), epoll-style `uevent_data_t` payload, and shared `uorb::ConsumePolicy` (`kSingle` / `kLatestOnly` / `kDrainAll`) across `uorb::EventLoop` and `uorb::AsyncDispatcher`.
- Add thread-safe `uorb::AsyncDispatcher` (`<uorb/async_dispatcher.h>`) with explicit `Start(ThreadConfig)`, `ScopedSubscription`, and safe cross-thread/self `Unsubscribe()`.
- Add `orb_strerror()`, `orb_for_each_topic()`, `uorb::publish<Topic>()` / `uorb::copy<Topic>()` / `uorb::publish_bytes<Topic>()` / `uorb::copy_bytes<Topic>()`, and `UORB_ENABLE_PUBLISH_TIMESTAMP` compile-time toggle (default `0`).
- Add `scripts/check_mcu_gates.sh` Cortex-M3 `-Os` Flash/RAM/`.rodata`/`0 __atomic_*_8`/`0 __cxa_guard_*`/`0 .init_array` gate and enable CMake `UORB_INSTALL` (`uorb::uorb`, `uorb::uevent`, `find_package(uorb CONFIG)`, relocatable `uorb.pc`).
- Expand GitHub Actions CI with Cortex-M3 MCU gates, strict GCC/Clang `-fno-exceptions -fno-rtti -Werror` (C++14/17/20), ARM64 weak-memory stress (`ubuntu-24.04-arm`), 32-bit multilib (`-m32`), TSan 1-stripe stress, and `MinSizeRel` install consumer checks.

### Changed

- Evolve core `DeviceNode` into a unified 32-bit lock-free Try-CAS engine (`STATE_PP` 2-slot ping-pong for `queue_size == 1`, exact non-power-of-two `0 B/slot` contiguous inline ring for `queue_size >= 2`), shrinking `DeviceNode` to `20 B` (32-bit) / `32 B` (64-bit) with `TS=0` default.
- Split `orb_metadata` strictly into `.rodata` paired with a single per-topic `.bss` `o_node` pointer slot (`4 B` on 32-bit MCU / `8 B` on 64-bit) and eliminate `DeviceMaster` `.init_array` static constructor via `pthread_once` + constexpr intrusive list.
- Remove raw synchronous publish callback hooks and separate `uorb_uevent` bridge library; unify notification on `orb_sub_event_source()` + striped `ARMED` edge-triggered waiters.
- Lazily allocate `SubscriberEventSource` on first `orb_sub_event_source()` via lock-free CAS, reducing polling-only `ReceiverLocal` to `12 B` (32-bit) / `24 B` (64-bit).
- Decouple event multiplexing into standalone `uevent` with zero-allocation intrusive ready queue, partitioned `deadline_head_` list, monotonic `wait_until_ns()`, and `UORB_ENABLE_PI_MUTEX` support.
- Replace virtual dispatch with CRTP in `uorb::Subscription`, adopt negative `orb_err` enum codes throughout the C API, lower CMake minimum version to 3.5, and support `-fno-exceptions -fno-rtti` with zero STL containers in library code.

### Removed

- Remove multi-instance topic support (`orb_pub_create_multi()`, `orb_sub_create_multi()`, `orb_group_count()`, `ORB_MULTI_MAX_INSTANCES`, `ORB_ERR_EXIST`, `<uorb/publication_multi.h>`, `BytesPublicationMulti`, and `instance` parameters on `orb_exists()` / `orb_get_topic_status()` / `orb_topic_visitor_fn` / `orb_topic_preallocate()` / `Subscription` / `BytesSubscription` / `SubscriptionInterval` / `EventLoop` / `AsyncDispatcher`) in favor of 1:1 named topics (separate `ORB_DEFINE` topics or `.msg` `# TOPICS` aliases).

### Fixed

- Add 24-hour timeout chunking and macOS/POSIX `EINTR` retry to `uevent::base::ConditionVariable::wait_until_ns()` to prevent 32-bit RTOS `time_t`/tick overflow.
- Fix Clang UBSan `-fsanitize=enum` violation in `orb_strerror` unit test and eliminate macOS VM scheduling flakes in `EventPollInternalTest` and `ConditionVariableTest`.
- Prevent AB-BA deadlocks and UAF races across `DeviceNode` waiter teardown, `EventSource::ClearWakeup()`, `EventPoll` destruction, and `AsyncDispatcher` cross-thread unsubscribe.
- Guard `uorb_tcp_topic_listener` against variable-length byte-stream topics and silence unused-variable warning in Release builds.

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
