# UMX (µ Message eXchange)

![Tests](https://github.com/ShawnFeng0/umx/actions/workflows/tests.yml/badge.svg)

English | [中文](README_CN.md)

**UMX** is a lightweight, zero-codegen, lock-free messaging framework for **embedded RTOS** and **robotics** systems. A single unified lock-free channel engine seamlessly spans **intra-process / MCU** (`StaticRegion` / `HeapRegion`) and **daemonless cross-process shared memory** (`ShmRegion` on Linux & macOS).

> **v0.1.0** is a clean-slate rewrite on the `next` branch (the historic PX4-derived `uorb` codebase remains preserved on `main`).

## Key Highlights

- **Zero code generation**: Publish any native `trivially_copyable && standard_layout` C/C++ `struct` with compile-time GCC/Clang-normalized `TypeHash<T>()`, or attach any external codec (Protobuf / Nanopb / FlatBuffers / MessagePack) via `umx::Codec<T>`.
- **Dual lock-free data planes (32-bit atomics only — native Cortex-M3 / ARMv7-M safe)**:
  - **`InlineRing`**: Fixed-size SeqLock ring with built-in 32B `SampleHeader`, zero-copy `Loan<T>`, `OverwriteOldest`/`RejectNew`, and `TransientLocal`/`Volatile`.
  - **`ZeroCopyRing`**: Contiguous zero-hole circular `ByteArena` with single 32-bit packed CAS, **Shrink-on-Send**, 1-writer N-reader zero-copy `BytesView`, and `HeldTable` `SIGKILL` lease reclamation.
- **Daemonless cross-process SHM & fast wakeup**:
  - Named file `mmap` (`/dev/shm/umx/<domain>/...` on Linux, `/tmp/umx/<domain>/...` on macOS) with `flock` crash recovery, `posix_fallocate` / `F_PREALLOCATE` anti-`SIGBUS`, and zero raw pointers.
  - Vyukov `Eventcount` zero-RMW notify fast path + Linux `futex` / Linux 5.16+ `SYS_futex_waitv` + macOS `os_sync_wait_on_address` + RTOS zero-heap `Mutex`/`CondVar`.
- **Zero implicit threads**:
  - `Node`, `InlineRing`, `ZeroCopyRing`, and `EventLoop` (`OnData` + `OnDataWithDeadline` + phase-aligned `AddPeriodic`) spawn **zero** background threads.
  - Optional explicit single-thread `AsyncDispatcher` and opt-in lazy one-line `include/umx/easy.h` (`umx::Publish` / `umx::Read` / `umx::Subscribe`).
- **Dual API**: C++14 (`-fno-exceptions -fno-rtti`, zero STL containers) + stable **pure C11 ABI** (`<umx/umx_c.h>`).

## Quick Start

### 1. Typed Pub/Sub + Three-in-One `EventLoop` (C++14, 0 Threads)

```cpp
#include <umx/event_loop.h>
#include <umx/node.h>
#include <umx/topic.h>

struct ImuSample {
  static constexpr uint32_t kSchemaVersion = 1u;
  uint32_t seq;
  float gyro[3];
};
UMX_ASSERT_WIRE_POD(ImuSample, 16);

static constexpr umx::TopicGroup<ImuSample> kImu("/sensor/imu");

int main() {
  umx::Node node;
  auto pub = node.Advertise(kImu[0]);
  auto sub = node.Subscribe(kImu[0]);

  umx::EventLoop loop;
  loop.OnDataWithDeadline(
      sub, 100ULL * umx::pal::kNsPerMs,
      [](const ImuSample &s, const umx::SampleMeta &meta) { /* handle data */ },
      []() { /* watchdog timeout */ });
  loop.AddPeriodic(10ULL * umx::pal::kNsPerMs, [&]() {
    if (auto loan = pub.LoanSample()) {
      loan->seq++;
      loan.Send();
    }
  });
  loop.Run();
}
```

### 2. One-Line Convenience Facade (`<umx/easy.h>`)

```cpp
#include <umx/easy.h>

umx::Publish("/demo/imu", ImuSample{1, {0.1f, 0.2f, 0.3f}});

ImuSample latest{};
umx::Read("/demo/imu", &latest);

auto guard = umx::Subscribe<ImuSample>("/demo/imu", [](const ImuSample &m) {
  // Runs on lazily started AsyncDispatcher; RAII guard synchronously detaches on exit.
});
```

### 3. Pure C11 ABI (`<umx/umx_c.h>`)

See [examples/c_api_demo.c](examples/c_api_demo.c), [examples/basic_pubsub.cc](examples/basic_pubsub.cc), and [examples/zero_copy_bytes.cc](examples/zero_copy_bytes.cc).

## Build & Test

### Linux / macOS (SHM Enabled)

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
  -DUMX_BUILD_TESTS=ON -DUMX_BUILD_EXAMPLES=ON
cmake --build build -j
ctest --test-dir build --output-on-failure

# Run examples & latency benchmark
./build/example_basic_pubsub
./build/example_zero_copy_bytes
./build/example_c_api_demo
./build/umx_bench
```

### MCU / RTOS (`UMX_ENABLE_SHM=OFF`, Zero SHM / OS Dependencies)

```bash
cmake -S . -B build-mcu -DCMAKE_BUILD_TYPE=MinSizeRel \
  -DUMX_ENABLE_SHM=OFF -DUMX_BUILD_TESTS=ON
cmake --build build-mcu -j
ctest --test-dir build-mcu --output-on-failure
```

For real ARM Cortex-M3 (64 KB SRAM) hardware-emulated RTOS verification on both **Zephyr OS** and **Apache NuttX** under QEMU, see [tests/rtos/run_rtos_qemu.sh](tests/rtos/run_rtos_qemu.sh).

## Verified Performance & Footprint (v0.1.0)

| Metric | Measured Result | Environment |
|---|---:|---|
| Intra-process `InlineRing` 32B `Publish + TryTake` (P50 / P99) | **0.042 µs / 0.083 µs** | ARM64 Linux 6.8, GCC 13 `-O3` |
| Cross-process SHM half-RTT busy-spin (P50 / P99) | **0.167 µs / 0.250 µs** | ARM64 Linux 6.8, GCC 13 `-O3` |
| Cross-process `ZeroCopyRing` **1 MB frame** half-RTT (mean / P50) | **8.7 µs / 11.6 µs** | ARM64 Linux 6.8 VM, GCC 13 `-O3` |
| MCU core footprint (`pal + types + region + wake + inline_ring`) | **15.1 KB `.text`** | `SHM=OFF`, GCC 13 `-Os` |
| Zephyr v3.7.0 Cortex-M3 full 11/11 smoke ELF | **53.9 KB Flash / 31.7 KB RAM** | QEMU `qemu_cortex_m3` (64 KB SRAM) |

## Documentation

- Requirements & User API Backlog (CN): [docs/requirements.md](docs/requirements.md)
- Architecture & Design Baseline (CN): [docs/umx_design.md](docs/umx_design.md)
- Component Architecture Overview: [ARCHITECTURE.md](ARCHITECTURE.md)
- Engineering Invariants & RTOS Rules: [AGENT.md](AGENT.md)
- Changelog: [CHANGELOG.md](CHANGELOG.md)
