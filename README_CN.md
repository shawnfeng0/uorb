# uORB

![Tests](https://github.com/ShawnFeng0/uorb/actions/workflows/tests.yml/badge.svg)

[English](README.md) | 中文

**uORB**（Micro Object Request Broker）是一个面向 **Linux**、**macOS** 与 **POSIX RTOS（NuttX / Zephyr）** 的轻量级、无锁异步发布/订阅线程间通信库，源自 PX4 飞控中间件并针对极简 Flash/RAM 占用与实时确定性进行了深度重构。

## 核心特性

- **无锁数据面与极致内存占用**：
  - `queue_size == 1`：双槽 `STATE_PP` 乒乓快照 + 乐观 SeqLock 无锁读。
  - `queue_size >= 2`：精确任意深度（含非 2 的幂）`0 B/slot` 尾随内联环形缓冲区。
  - `Publish()` / `Copy()` / `RearmWaiter()` 全链路无锁；默认关闭时间戳时单节点 `DeviceNode` 仅 **`20 B`（32-bit MCU）/ `32 B`（64-bit）**，`orb_metadata` 严格落盘 `.rodata`（`0 .data`、`0 .init_array`）；轮询订阅者按需懒分配 `SubscriberEventSource`，仅占 **`12 B`（32-bit）/ `24 B`（64-bit）**。
- **变长字节流与写端零拷贝 Loan 缩容（`<uorb/bytes.h>`）**：
  - `ORB_DECLARE_BYTES` / `ORB_DEFINE_BYTES(name, cap_bytes [, durability [, max_instances]])`，对定长话题与普通订阅者 **0 字节膨胀**。
  - 覆盖式 BipBuffer 字节环（4 B 帧头、环尾 `SKIP` 防跨界），支持无锁 `orb_sub_copy_bytes()` 与写端原地 `orb_pub_loan_bytes()` + `orb_pub_loan_send(actual_len)` 尾部收缩 / `orb_pub_loan_cancel()`。
- **事件循环与异步派发（`uevent`、`<uorb/event_loop.h>`、`<uorb/async_dispatcher.h>`）**：
  - 独立零线程 `uevent` 多路等待原语（侵入式就绪队列、单事件看门狗、24 小时超时分片、单次/周期定时器）。
  - 零线程用户自驱 `uorb::EventLoop` 与线程安全 `uorb::AsyncDispatcher`（显式 `Start()` 可配栈大小与优先级），统一支持定长结构体（`Subscribe<T>`）与变长字节流（`SubscribeBytes<T>`）。
- **嵌入式 / RTOS 就绪**：
  - 完整兼容 C++14 + `-fno-exceptions -fno-rtti`（库内零 STL 容器），支持 `orb_set_allocator()` / `uevent_set_allocator()` 静态内存池、`orb_topic_preallocate()`、可选 `UORB_ENABLE_PI_MUTEX` 优先级继承锁，并通过 Cortex-M3 `-Os` 门禁（`libuorb.a + libuevent.a` 合计 `~11.2 KiB`，`0 __atomic_*_8`、`0 __cxa_guard_*`、`0 .init_array`）。

## 构建、测试与安装

```bash
# 编译并运行全部测试与示例
cmake -B build -DCMAKE_BUILD_TYPE=Release -DUORB_BUILD_TESTS=ON -DUORB_BUILD_EXAMPLES=ON
cmake --build build --parallel
ctest --test-dir build --output-on-failure

# 运行 Cortex-M3 -Os 体积与符号洁净门禁（需 arm-none-eabi-gcc）
timeout 60 bash scripts/check_mcu_gates.sh

# 安装并通过 find_package(uorb CONFIG REQUIRED) 或 pkg-config 消费
cmake --install build --prefix /opt/uorb
```

在下游 CMake 项目中引入：

```cmake
# 通过已安装包引入
find_package(uorb CONFIG REQUIRED)
target_link_libraries(my_app PRIVATE uorb::uorb)

# 或通过 add_subdirectory 引入（作为子项目时 UORB_INSTALL 默认关闭）
add_subdirectory(third_party/uorb)
target_link_libraries(my_app PRIVATE uorb::uorb)
```

### 依赖关系

- 需要支持 C++14 的编译器（`GCC` / `Clang`），支持 Linux / macOS / POSIX RTOS（暂不支持 Windows 原生 MSVC）。
- `.msg` 代码生成器为可选项（手动使用 `ORB_DEFINE` / `ORB_DEFINE_BYTES` 时无需 Python）：
  ```bash
  pip3 install -r tools/msg/tools/requirements.txt
  ```

## 文档

- [架构设计说明](ARCHITECTURE.md)
- [入门指导](docs/getting_started_cn.md)（[English Guide](docs/getting_started.md)）
- [与 PX4 uORB 的对比](docs/comparison_with_px4_uorb.md)
- 公共 C API：[include/uorb/uorb.h](include/uorb/uorb.h)
- C++ 封装：[include/uorb/](include/uorb)（`publication.h`、`subscription.h`、`bytes.h`、`event_loop.h`、`async_dispatcher.h`）
- [变更日志](CHANGELOG.md)

## 示例与工具

- [C 发布/订阅与多路等待示例](examples/c_pub_sub)
- [C++ 发布/订阅、多实例、限频订阅、EventLoop 与变长字节流示例](examples/cpp_pub_sub)
- [TCP 话题监听器库](tools/uorb_tcp_topic_listener_lib) 与 [示例](examples/tcp_topic_listener)（支持进程外实时监控话题数据）
