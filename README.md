# uORB

![Tests](https://github.com/ShawnFeng0/uorb/actions/workflows/tests.yml/badge.svg)

English | [中文](README_CN.md)

**uORB** (Micro Object Request Broker) is a lightweight, lock-free POSIX/RTOS asynchronous publish/subscribe messaging library for inter-thread communication, originally inspired by PX4 Autopilot and redesigned for minimal Flash/RAM footprint and real-time determinism on **Linux**, **macOS**, and **POSIX RTOS (NuttX / Zephyr)**.

## Key Features

- **Lock-Free Data Plane & Ultra-Compact Footprints**:
  - `queue_size == 1`: 2-slot `STATE_PP` ping-pong snapshot with optimistic SeqLock reads.
  - `queue_size >= 2`: Exact non-power-of-two `0 B/slot` contiguous inline ring buffer.
  - Lock-free Try-CAS `Publish()` / `Copy()` / `RearmWaiter()`, `DeviceNode` = **`20 B` (32-bit MCU) / `32 B` (64-bit)** (`TS=0` default), `orb_metadata` strictly in `.rodata` (`0 .data`, `0 .init_array`), and polling-only subscribers = **`12 B` (32-bit) / `24 B` (64-bit)** via lazy `SubscriberEventSource`.
- **Variable-Length Byte Streams with Writer-Side Zero-Copy Loan (`<uorb/bytes.h>`)**:
  - `ORB_DECLARE_BYTES` / `ORB_DEFINE_BYTES(name, cap_bytes [, durability [, max_instances]])` with zero overhead on fixed-size topics or subscribers.
  - Overwrite BipBuffer byte ring (`4 B` frame header, end-of-ring `SKIP` wraparound), lock-free optimistic `orb_sub_copy_bytes()`, and writer-side `orb_pub_loan_bytes()` + `orb_pub_loan_send(actual_len)` tail shrink / `orb_pub_loan_cancel()`.
- **Unified Event Loop & Async Dispatcher (`uevent`, `<uorb/event_loop.h>`, `<uorb/async_dispatcher.h>`)**:
  - Standalone zero-thread `uevent` multiplexing primitive with intrusive FIFO ready queues, per-event monotonic deadlines (24h chunked waits), and one-shot/periodic timers.
  - Caller-driven `uorb::EventLoop` (zero implicit threads) and thread-safe `uorb::AsyncDispatcher` (explicit `Start()` with stack/priority config) supporting both fixed structs (`Subscribe<T>`) and byte streams (`SubscribeBytes<T>`).
- **Embedded / RTOS Ready**:
  - C++14 + `-fno-exceptions -fno-rtti` clean (zero STL containers in library code), pluggable allocator (`orb_set_allocator` / `uevent_set_allocator`), `orb_topic_preallocate()`, optional `UORB_ENABLE_PI_MUTEX`, and Cortex-M3 `-Os` gate verified (`~11.2 KiB` combined `libuorb.a + libuevent.a`, `0 __atomic_*_8`, `0 __cxa_guard_*`, `0 .init_array`).

## Build, Test & Install

```bash
# Configure, build, and run tests + examples
cmake -B build -DCMAKE_BUILD_TYPE=Release -DUORB_BUILD_TESTS=ON -DUORB_BUILD_EXAMPLES=ON
cmake --build build --parallel
ctest --test-dir build --output-on-failure

# Run Cortex-M3 -Os Flash/RAM/symbol gates (requires arm-none-eabi-gcc)
timeout 60 bash scripts/check_mcu_gates.sh

# Install and consume via find_package(uorb CONFIG REQUIRED) or pkg-config
cmake --install build --prefix /opt/uorb
```

In downstream CMake projects:

```cmake
# Via installed package
find_package(uorb CONFIG REQUIRED)
target_link_libraries(my_app PRIVATE uorb::uorb)

# Or via add_subdirectory (UORB_INSTALL defaults to OFF for subprojects)
add_subdirectory(third_party/uorb)
target_link_libraries(my_app PRIVATE uorb::uorb)
```

### Dependencies

- C++14 compiler (`GCC` / `Clang`) on POSIX platforms (Linux / macOS / POSIX RTOS). Native Windows/MSVC builds are not supported.
- Optional `.msg` code generator (not required for manual `ORB_DEFINE` / `ORB_DEFINE_BYTES` topics):
  ```bash
  pip3 install -r tools/msg/tools/requirements.txt
  ```

## Documentation

- [Architecture Overview](ARCHITECTURE.md)
- [Getting Started Guide](docs/getting_started.md) ([中文指南](docs/getting_started_cn.md))
- [Comparison with PX4 uORB](docs/comparison_with_px4_uorb.md)
- Public C API: [include/uorb/uorb.h](include/uorb/uorb.h)
- C++ Wrappers: [include/uorb/](include/uorb) (`publication.h`, `subscription.h`, `bytes.h`, `event_loop.h`, `async_dispatcher.h`)
- [Changelog](CHANGELOG.md)

## Examples & Tools

- [C publish/subscribe & event poll](examples/c_pub_sub)
- [C++ publish/subscribe, multi-instance, interval, EventLoop & byte streams](examples/cpp_pub_sub)
- [TCP topic listener library](tools/uorb_tcp_topic_listener_lib) & [example](examples/tcp_topic_listener) for live out-of-process topic monitoring
