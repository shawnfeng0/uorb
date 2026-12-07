# UMX（µ Message eXchange）

![Tests](https://github.com/ShawnFeng0/umx/actions/workflows/tests.yml/badge.svg)

[English](README.md) | 中文

**UMX** 是面向 **嵌入式 RTOS** 与 **机器人系统** 的轻量级、零代码生成、无锁通信框架。通过一套统一的无锁内存通道内核，透明覆盖 **进程内 / MCU**（`StaticRegion` / `HeapRegion`）与 **无 Daemon 跨进程共享内存**（Linux / macOS `ShmRegion`）。

> **v0.1.0** 是 `next` 分支上从零重构的全新架构（历史 PX4 uORB 派生代码完整保留在 `main` 分支）。

## 核心特性

- **零代码生成**：直接发送任意 `trivially_copyable && standard_layout` 原生 C/C++ `struct`，编译期自动生成 GCC/Clang 一致的 `TypeHash<T>()`；同时提供可插拔 `umx::Codec<T>` 原地编码接口对接 Protobuf / Nanopb / FlatBuffers / MessagePack。
- **双模式无锁通道（全 32-bit 原子，原生支持 Cortex-M3 / ARMv7-M）**：
  - **`InlineRing`**：定长 SeqLock 无锁环，内置 32B `SampleHeader`、零拷贝 `Loan<T>`、`OverwriteOldest`/`RejectNew`、`TransientLocal`/`Volatile`。
  - **`ZeroCopyRing`**：连续无空洞环形 `ByteArena`（单 32-bit 打包 CAS + **原地编码自动缩容 Shrink-on-Send**）+ 1 写 N 读真零拷贝 `BytesView` + `HeldTable` `SIGKILL` 租约自动回收。
- **无 Daemon 跨进程 SHM 与极速唤醒**：
  - 具名文件 `mmap`（Linux `/dev/shm/umx/<domain>/...`、macOS `/tmp/umx/<domain>/...`），内置 `flock` 崩溃探测自愈、`posix_fallocate` / `F_PREALLOCATE` 物理页预分配防 `SIGBUS`，零裸指针偏移寻址。
  - Vyukov `Eventcount` 零 RMW 快路径通知 + Linux `futex` / Linux 5.16+ 原生单系统调用 `SYS_futex_waitv` + macOS `os_sync_wait_on_address` + RTOS 零堆 `Mutex`/`CondVar`。
- **零隐式后台线程**：
  - `Node`、`InlineRing`、`ZeroCopyRing` 与三合一 `EventLoop`（`OnData` + `OnDataWithDeadline` 看门狗 + 相位对齐 `AddPeriodic`）均**零隐式线程**。
  - 提供可选显式单线程 `AsyncDispatcher`，以及按需链接的 L3+ 极简一行入口 `include/umx/easy.h`（`umx::Publish` / `umx::Read` / `umx::Subscribe`）。
- **C++14 + 纯 C11 稳定 ABI**：核心库全程 `-fno-exceptions -fno-rtti`、零 STL 容器；提供完整纯 C11 头文件 `<umx/umx_c.h>`。

## 快速开始

### 1. 强类型 Pub/Sub + 三合一零线程 `EventLoop`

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
      [](const ImuSample &s, const umx::SampleMeta &meta) { /* 收到数据 */ },
      []() { /* 断流看门狗超时 */ });
  loop.AddPeriodic(10ULL * umx::pal::kNsPerMs, [&]() {
    if (auto loan = pub.LoanSample()) {
      loan->seq++;
      loan.Send();
    }
  });
  loop.Run();
}
```

### 2. 一行极简便捷层（`<umx/easy.h>`）

```cpp
#include <umx/easy.h>

umx::Publish("/demo/imu", ImuSample{1, {0.1f, 0.2f, 0.3f}});

ImuSample latest{};
umx::Read("/demo/imu", &latest);

auto guard = umx::Subscribe<ImuSample>("/demo/imu", [](const ImuSample &m) {
  // 懒启动单 AsyncDispatcher；guard 析构时同步等待在途回调结束后摘除。
});
```

### 3. 纯 C11 ABI（`<umx/umx_c.h>`）

完整示例参见 [examples/c_api_demo.c](examples/c_api_demo.c)、[examples/basic_pubsub.cc](examples/basic_pubsub.cc) 与 [examples/zero_copy_bytes.cc](examples/zero_copy_bytes.cc)。

## 编译与测试

### Linux / macOS（开启跨进程 SHM）

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
  -DUMX_BUILD_TESTS=ON -DUMX_BUILD_EXAMPLES=ON
cmake --build build -j
ctest --test-dir build --output-on-failure

# 运行示例与延迟基准测试
./build/example_basic_pubsub
./build/example_zero_copy_bytes
./build/example_c_api_demo
./build/umx_bench
```

### MCU / RTOS 裁剪构建（`UMX_ENABLE_SHM=OFF`）

```bash
cmake -S . -B build-mcu -DCMAKE_BUILD_TYPE=MinSizeRel \
  -DUMX_ENABLE_SHM=OFF -DUMX_BUILD_TESTS=ON
cmake --build build-mcu -j
ctest --test-dir build-mcu --output-on-failure
```

ARM Cortex-M3（64 KB SRAM）真实 RTOS 自动化验证（**Zephyr v3.7.0** + **Apache NuttX** QEMU）脚本见 [tests/rtos/run_rtos_qemu.sh](tests/rtos/run_rtos_qemu.sh)。

## 实测性能与资源占用（v0.1.0）

| 指标 | 实测结果 | 测试环境 |
|---|---:|---|
| 进程内 `InlineRing` 32B `Publish + TryTake`（P50 / P99） | **0.042 µs / 0.083 µs** | ARM64 Linux 6.8, GCC 13 `-O3` |
| 跨进程 SHM 半往返忙等（P50 / P99） | **0.167 µs / 0.250 µs** | ARM64 Linux 6.8, GCC 13 `-O3` |
| 跨进程 `ZeroCopyRing` **1 MB 整帧**半往返（Mean / P50） | **8.7 µs / 11.6 µs** | ARM64 Linux 6.8 VM, GCC 13 `-O3` |
| MCU 最小通信核心体积（`pal + types + region + wake + inline_ring`） | **15.1 KB `.text`** | `SHM=OFF`, GCC 13 `-Os` |
| Zephyr v3.7.0 Cortex-M3 完整 11/11 冒烟固件 | **53.9 KB Flash / 31.7 KB RAM** | QEMU `qemu_cortex_m3`（64 KB SRAM） |

## 相关文档

- 需求规格与用户 API 使用需求总表：[docs/requirements.md](docs/requirements.md)
- 架构设计基准（Source of Truth）：[docs/umx_design.md](docs/umx_design.md)
- 分层组件架构说明：[ARCHITECTURE.md](ARCHITECTURE.md)
- 工程约束与 RTOS 开发注意事项：[AGENT.md](AGENT.md)
- 变更日志：[CHANGELOG.md](CHANGELOG.md)
