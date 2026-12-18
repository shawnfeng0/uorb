# uORB Architecture

This document describes the architecture of the uORB (micro Object Request Broker) library, including its two-layer component structure, dependencies, and design principles.

## Overview

uORB is a lightweight publish/subscribe messaging system designed for real-time embedded systems. It is structured as a clean two-layer stack: a standalone generic wait/multiplexing primitive (`uevent`) at the bottom, and the uORB pub/sub library (`uorb`) directly on top.

## Component Structure

The library is organized into two layered components:

```
┌────────────────────────────────────────────────────────────────────┐
│                    uorb (Pub/Sub & Dispatchers)                    │
│  ┌──────────────┐ ┌──────────────┐ ┌────────────┐ ┌─────────────┐  │
│  │ DeviceMaster │ │  DeviceNode  │ │  uorb.cc   │ │ EventLoop / │  │
│  │              │ │ (SeqLock +   │ │ (C API +   │ │ AsyncDisp.  │  │
│  │              │ │  waiters)    │ │ EventSrc)  │ │ (C++ API)   │  │
│  └──────────────┘ └──────────────┘ └────────────┘ └─────────────┘  │
└─────────────────────────────────┬──────────────────────────────────┘
                                  │ depends on
                                  ▼
┌────────────────────────────────────────────────────────────────────┐
│                 uevent (Generic Event/Wait Primitive)              │
│  ┌──────────────┐ ┌──────────────┐ ┌────────────────────────────┐  │
│  │  EventPoll   │ │ EventSource  │ │ uevent_* C API + Timers    │  │
│  └──────────────┘ └──────────────┘ └────────────────────────────┘  │
└────────────────────────────────────────────────────────────────────┘
```

## Component Details

### 1. uevent (Generic Event/Wait Primitive)

A standalone generic event-multiplexing library with zero dependency on uORB and zero internal threads. Analogous to OS `k_poll` / `wait_queue` primitives.

**Source files:**
- `components/uevent/src/uevent.cc` - Event loop C API, manual & timer sources
- `components/uevent/src/uevent_source.cc` - `EventSource` notification & wakeup teardown
- `components/uevent/src/event_poll.h` - Intrusive zero-alloc `EventPoll` implementation

**Headers:**
- `components/uevent/include/uevent/uevent.h` - Public C API
- `components/uevent/include/uevent/uevent_source.h` - `uevent::EventSource` base class

**Dependencies:**
- POSIX `pthread` only (zero dependency on uORB)

**Key features:**
- Event base management (`uevent_create`, `uevent_destroy`, `uevent_loop`, `uevent_loopbreak`)
- Zero-allocation intrusive FIFO ready queue and partitioned monotonic deadline list (`deadline_head_`)
- 24-hour chunked `ConditionVariable::wait_until_ns()` with `EINTR` retry for 32-bit RTOS safety
- Built-in manual-trigger sources and one-shot/periodic timers
- Custom allocator hook (`uevent_set_allocator`) and borrowed `EventSource` views (`is_owned_by_uevent() == false`)

### 2. uorb (Pub/Sub, Variable-Length Byte Streams & Dispatchers)

The publish/subscribe library built directly on `uevent::EventSource`. Spawns **zero implicit threads** and exposes **no raw synchronous publish callback hooks**.

**Source files:**
- `src/device_master.cc` - Topic registry (`pthread_once`-initialized lock, `0 .init_array`), O(1) lookup, and single contiguous `DeviceNode` + trailing buffer allocation (`CreateNodeLocked`)
- `src/device_node.cc` - Lock-free Try-CAS `Publish()` / `Copy()` via 32-bit `ctrl_` (`STATE_PP` + exact non-pow2 `0 B/slot` ring), variable-length overwrite byte ring (`BytesRingHeader` + BipBuffer `SKIP` + 2-epoch writer `LoanBytes` shrink/cancel), and striped `ARMED` edge waiter list
- `src/uorb.cc` - C API, compact `ReceiverLocal` (`12 B` M3 / `24 B` x64), and lazily allocated `SubscriberEventSource` (`64 B` M3 / `96 B` x64)
- `src/async_dispatcher.cc` - Non-template `uorb::AsyncDispatcher` worker engine

**Headers:**
- `include/uorb/uorb.h` - Public C API (fixed & variable-length byte topics, `orb_sub_event_source()`, allocator hooks)
- `include/uorb/bytes.h` - C++14 RAII `BytesLoan`, `BytesPublication`, `BytesPublicationMulti`, `BytesSubscription`
- `include/uorb/publication.h` - C++ `Publication` / `PublicationData`
- `include/uorb/publication_multi.h` - C++ `PublicationMulti` / `PublicationMultiData`
- `include/uorb/subscription.h` - C++ `Subscription` / `SubscriptionData`
- `include/uorb/subscription_interval.h` - C++ `SubscriptionInterval`
- `include/uorb/event_loop.h` - Single-threaded, user-driven `uorb::EventLoop` (`Subscribe` + `SubscribeBytes`, 0 threads)
- `include/uorb/async_dispatcher.h` - Thread-safe `uorb::AsyncDispatcher` (`Subscribe` + `SubscribeBytes`, explicit `Start()`)

**Dependencies:**
- `uevent` + POSIX `Threads::Threads`

**Key features:**
- Compact `DeviceNode` (`32 B` on x86_64 / `20 B` on 32-bit MCU with `UORB_ENABLE_PUBLISH_TIMESTAMP=0` default, or `40 B` / `28 B` with `-DUORB_ENABLE_PUBLISH_TIMESTAMP=1`) with its trailing ring buffer allocated in a **single contiguous allocation** (`offset == sizeof(DeviceNode)`)
- Variable-length byte-stream topics (`ORB_DEFINE_BYTES`) attach an inline `BytesRingHeader` (`36 B`) only for byte topics (0 B overhead on fixed-size `DeviceNode` and `ReceiverLocal`), supporting lock-free overwrite `CopyBytes()` and writer-side zero-copy `LoanBytes()` + `LoanBytesSend(actual_len)` shrink / `LoanBytesCancel()` with 2-epoch reader drain
- Flash-friendly `orb_metadata` (`40 B` on x86_64 / `24 B` on 32-bit MCU strictly in `.rodata`) paired with per-topic `.bss` instance tables (`o_instances`, configurable capacity `o_max_instances`)
- Fully lock-free `Publish()`, `Copy()`, `PublishBytes()`, `CopyBytes()`, and `RearmWaiter()` via unified 32-bit `ctrl_`
- Pluggable full-stack RTOS allocator (`orb_set_allocator` forwards to `uevent_set_allocator`, `orb_topic_preallocate`) for zero-heap hot paths
- Configurable priority-inheritance internal locks via `UORB_ENABLE_PI_MUTEX` (`1` on `__NuttX__`, opt-in `-DUORB_ENABLE_PI_MUTEX=1` on Linux `PREEMPT_RT`, fast static init by default on desktop POSIX)
- Lazily allocated `orb_sub_event_source(sub)` borrowed `uevent_source_t` view (polling-only subscribers pay only `12 B` / `24 B`)
- `EventLoop` (caller-driven, zero threads) and `AsyncDispatcher` (explicit background worker thread)

## Directory Structure

```
uorb/
├── CMakeLists.txt
├── cmake/                            # Package config (uorbConfig.cmake.in, uorb.pc.in), GTest, version
├── include/
│   └── uorb/                         # uorb public headers
│       ├── uorb.h
│       ├── bytes.h
│       ├── publication.h
│       ├── publication_multi.h
│       ├── subscription.h
│       ├── subscription_interval.h
│       ├── event_loop.h
│       └── async_dispatcher.h
├── src/                              # uorb source files
│   ├── base/
│   │   ├── allocator.h
│   │   ├── mutex.h
│   │   └── intrusive_list/
│   ├── async_dispatcher.cc
│   ├── device_master.cc / .h
│   ├── device_node.cc / .h
│   └── uorb.cc
├── components/
│   └── uevent/                       # Standalone uevent component
│       ├── CMakeLists.txt
│       ├── include/uevent/
│       │   ├── uevent.h
│       │   └── uevent_source.h
│       ├── src/
│       │   ├── event_poll.h
│       │   ├── uevent.cc
│       │   ├── uevent_source.cc
│       │   └── uevent_base/
│       │       ├── allocator.h
│       │       ├── mutex.h
│       │       └── condition_variable.h
│       └── tests/
│           ├── condition_variable_test.cc
│           └── uevent_test.cc
├── scripts/
│   └── check_mcu_gates.sh            # Cortex-M3 -Os size, .rodata/.init_array & symbol hygiene gate
├── tests/                            # Unified test suite & benchmark
│   ├── msg/
│   ├── uorb_unit_test.cc / .h
│   ├── uorb_event_source_test.cc
│   ├── event_loop_test.cc
│   ├── event_poll_internal_test.cc
│   ├── bytes_stream_test.cc
│   └── device_master_bench.cc
├── examples/
└── tools/
    └── uorb_tcp_topic_listener_lib/
```

## Notification & Callback Architecture

uORB intentionally does **not** expose any raw synchronous publish callback registration API. Executing arbitrary user code on the publisher's thread causes reentrancy bugs, AB-BA deadlocks with application mutexes, stack overflow on small RTOS stacks, and publisher stalls.

Instead, `Publish()` performs only an O(1) wakeup signal on bound `uevent::EventSource` waiters (identical in spirit to Linux `wake_up()` or Zephyr `k_poll_signal_raise()`):

```
Publisher Thread (Publish)
  │
  ├─ 1. Lock-free Try-CAS WRITING_BIT on 32-bit ctrl_ → write slot (STATE_PP or 0 B/slot ring) → commit ctrl_ (seq_cst)
  │     (Both Publish() and Copy() are 100% lock-free hot paths; concurrent Publish() collides cleanly with ORB_ERR_BUSY)
  │
  └─ 2. if (waiters_head_ & ARMED) (Dekker seq_cst edge fast-path):
        DeviceNode::NotifyWaiters()
          └─ g_wait_stripes[] (PI) → clear ARMED, signal entries → EventSource::notify_waiters()
                └─► uevent_loop() / uorb::EventLoop (caller thread, 0 implicit threads)
                    OR uorb::AsyncDispatcher (dedicated worker thread via explicit Start())
                      └─ Copy() + lock-free RearmWaiter() + execute callback with O(1) stack & 0 uORB locks
```

| Pattern | Runs Callback On | Spawns Thread | Stack Depth | When to Use |
| :--- | :--- | :---: | :---: | :--- |
| **`Copy` / `Update` + `uevent_loop`** | Caller's thread | No | O(1) | C / C++ polling or custom event loop integration |
| **`uorb::EventLoop`** (`<uorb/event_loop.h>`) | Caller's thread (`Run` / `RunOnce`) | No | O(1) | Typed topic & timer callbacks on an existing application thread |
| **`uorb::AsyncDispatcher`** (`<uorb/async_dispatcher.h>`) | Dedicated POSIX worker thread | Explicit (`Start()`) | O(1) | Thread-safe async `Subscribe()` / `Unsubscribe()` with configurable priority & stack |

### Using `uorb::AsyncDispatcher`

```cpp
#include <uorb/async_dispatcher.h>

uorb::AsyncDispatcher dispatcher;
dispatcher.Start();

// Thread-safe: safe to call from any thread, before or after Start().
auto sub = dispatcher.SubscribeScoped<uorb::msg::orb_test>([](const orb_test_s &msg) {
    // Runs on dispatcher's worker thread with zero uORB locks held.
    printf("Received asynchronously: %d\n", msg.val);
});

dispatcher.Stop();
```

### Using `uorb::EventLoop` (Zero Threads)

```cpp
#include <uorb/event_loop.h>

uorb::EventLoop loop;
loop.Subscribe<uorb::msg::orb_test>([](const orb_test_s &msg) {
    printf("Received: %d\n", msg.val);
});

loop.Run();  // Runs on caller's thread until loop.Quit()
```

## Build System

Key CMake targets:
- `uevent` - Generic event/wait primitive library (standalone)
- `uorb` - Pub/sub library + `EventLoop` / `AsyncDispatcher` (links `uevent`)
- `uorb_test` - Unified unit and integration test suite
- `uorb_bench` - Benchmarks

```bash
mkdir build && cd build
cmake .. -DUORB_BUILD_TESTS=ON -DUORB_BUILD_EXAMPLES=ON
make -j$(nproc)
ctest --output-on-failure
```
