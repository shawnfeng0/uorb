# UMX 需求规格与追踪总表（Requirements Backlog）

> 本文档集中记录 **UMX（µ Message eXchange）** 的产品需求、用户 API 使用需求、底层核心需求、验证标准与分期排期，作为持续补充与变更需求的统一入口。
> 架构细节与内存布局设计请配合参阅 [docs/umx_design.md](umx_design.md) 与 [ARCHITECTURE.md](../ARCHITECTURE.md)。

## 状态与编号约定

- 状态标记：`[x]` 已实现并验证 ｜ `[~]` 暂缓 / 调整排期 ｜ `[ ]` 待实现
- 编号规则：`REQ-NFR-*`（非功能/红线）、`REQ-API-*`（用户 API 体验）、`REQ-CORE-*`（通道/内存/唤醒）、`REQ-SCENARIO-*`（必测端到端业务场景与示例）、`REQ-LINK-*`（跨物理链路与桥接）、`REQ-CLI-*`（诊断工具）、`REQ-FUTURE-*`（v0.3+ 远期）

---

## 一、非功能性与工程底线需求（`REQ-NFR`）

| 编号 | 状态 | 目标版本 | 需求描述与验收标准 |
| :--- | :---: | :---: | :--- |
| **REQ-NFR-01** | `[x]` | v0.1 | **编译与零依赖**：核心库 `libumx.a` 兼容 C++14/C++17 + 纯 C11 稳定 ABI（零宏反射等 C++17 特性按 `#if __cplusplus >= 201703L` 自动启用，项目默认 C++17），`-fno-exceptions -fno-rtti -Wall -Wextra` 零警告；核心库零 STL 动态容器、零 `<chrono>`/`<iostream>`/`printf`、零第三方运行时依赖（POSIX 仅链接 `pthread`）。 |
| **REQ-NFR-02** | `[x]` | v0.1 | **零隐式后台线程**：`umx_pal`、`umx_ev`、`InlineRing`、`ZeroCopyRing`、`Node`、`EventLoop` 不创建任何隐式线程；线程仅由用户显式调用 `AsyncDispatcher::Start()` 或按需调用 `easy.h` 的 `Subscribe()` 创建。 |
| **REQ-NFR-03** | `[x]` | v0.1 | **跨平台 PAL 隔离**：L2/L3 零 OS 头文件；`umx_pal`（`pal_posix.cc`）一套代码通吃 Linux / macOS / Zephyr (`CONFIG_POSIX_API`) / Apache NuttX；`UMX_ENABLE_SHM=OFF` 零依赖裁剪至 MCU；保留纯原生 FreeRTOS 后端替换边界。 |
| **REQ-NFR-04** | `[x]` | v0.1 | **32-bit 原生无锁原子**：共享环与唤醒状态严禁 `std::atomic<uint64_t>`，全部限定在 32-bit 原子指令，确保无 64 位原子指令的 ARMv7-M（Cortex-M3）/ RISC-V MCU 原生无锁运行。 |
| **REQ-NFR-05** | `[x]` | v0.1 | **体积与性能红线**：`UMX_ENABLE_SHM=OFF` 最小核心 `.text < 20 KB`、热路径 0 堆分配；进程内小消息 `< 1 µs`、跨进程 SHM 唤醒 `< 10 µs`（忙时 `< 1 µs`）。 |
| **REQ-NFR-06** | `[x]` | v0.1 | **零信任 SHM 安全**：读端对 SHM 头与描述符中的偏移、长度、槽位数做 O(1) 边界校验，非法值返回 `UMX_ERR_CORRUPTED`，杜绝单进程踩坏内存导致其他进程 `SIGSEGV`。 |
| **REQ-NFR-07** | `[x]` | v0.1 | **四平台持续回归**：纯软件改动在 Linux（`linux-dev` ASan/LSan + TSan + GCC `-Os`/`-O3`）与 QEMU Cortex-M3（Zephyr + NuttX）全量验证，macOS 仅做编译检查；涉及 macOS 专有内核 API 时执行 macOS 原生实测。 |

---

## 二、用户 API 使用需求（`REQ-API`）

本节从**开发者视角**定义各类使用场景的 API 形态、生命周期约束与错误处理体验。

### 2.1 话题定义与零代码生成

- **`REQ-API-01` `[x]`（v0.1）原生结构体直传 & 零代码生成器**
  - 用户可直接发送任意满足 `is_trivially_copyable && is_standard_layout` 的 C/C++ `struct`（配合 `UMX_ASSERT_WIRE_POD(T, bytes)` 静态防隐式填充空洞），无需 `.msg` 文件或 Python 代码生成脚本。
  - **集中契约模式**：正式项目可在公共头文件中用 `constexpr umx::Topic<T>` 与 `constexpr umx::TopicGroup<T>` 集中声明路径、类型、QoS 与 `Scope`，编译期防拼错且一目了然。
  - **即写即用模式**：模块内部私有话题可直接传路径字符串（如 `node.Advertise<MyMsg>("/local/dbg")`），无需全局注册宏。
  - **强类型契约校验**：编译期自动生成 GCC/Clang 归一化的 `TypeHash<T>()`（支持可选 `T::kSchemaVersion` 与 `T::kTypeName`，与纯 C11 `umx_type_hash()` 位级一致）；类型或版本不匹配时在 `Advertise`/`Subscribe` 立即返回 `UMX_ERR_TYPE_MISMATCH`。

### 2.2 显式节点与多域隔离

- **`REQ-API-02` `[x]`（v0.1）显式 `Node` / `Domain` 与乱序启停**
  - 放弃全局单例，使用显式 `umx::Node` 对象管理通信域；通过 `NodeOptions` 或环境变量 `UMX_DOMAIN` / `UMX_SHM_DIR` 实现多实例与单测隔离，可配置 SHM 文件权限（默认 `0600`）。
  - **乱序启停**：订阅者可先于发布者启动并等待数据；发布者崩溃重启后递增 `epoch`，已有订阅者无需重建句柄自动无缝续接。

### 2.3 定长高速 Pub/Sub 与零拷贝借出

- **`REQ-API-03` `[x]`（v0.1）定长 `Publisher<T>` / `Subscriber<T>` / `Loan<T>`**
  - **发布侧**：支持拷贝发布 `pub.Publish(msg, stamp_ns, flags)` 以及零拷贝原地构造 `auto loan = pub.LoanSample(); loan->x = ...; loan.Send();`（`loan` 析构未提交自动 `Discard()`，不污染订阅端）；提供 `pub.SubscriberCount()` 便于无订阅者时暂停采集/编码省电。
  - **订阅侧**：支持非阻塞 `TryTake(&out, &meta)`、带超时/取消标记的阻塞 `Take(&out, timeout_ns, &meta, &cancel)`、`HasData()`、`WaitForData(timeout_ns)` 与精确丢帧统计 `dropped_count()`。
  - **内置信封**：无需业务结构体手写时间戳，每条消息自动随路携带 `SampleMeta`（`seq`、`epoch`、`published_ns`、`stamp_ns`、`source_id`、`payload_len`、`flags`）。

### 2.4 多发布者场景与话题发现

- **`REQ-API-04` `[x]`（v0.1）`TopicGroup<T>` + 无锁 MPMC + `ListTopics`**
  - **多物理实体同类数据**（多 IMU、多电机、多温度传感器）：用 `constexpr TopicGroup<T>` 支持整型下标（`kImu[0]`）与字符串键（`kTemp["cpu"]`）零堆构造子话题，每实例物理独立通道、独立快照、独立丢帧与看门狗，无硬编码实例上限。
  - **多来源汇总事件流**（告警/日志）：单话题天然支持无锁 MPMC 发布，通过 `NodeOptions::source_id` / `SampleMeta::source_id` 区分来源。
  - **动态发现**：`node.ListTopics(prefix, cb, ctx)` 按严格路径段边界过滤（`/sensor/imu` 不误匹配 `/sensor/imu_raw`），无锁递归死锁风险（回调内可直接 `SubscribeRaw`）。

### 2.5 变长/大载荷真零拷贝与可插拔编解码

- **`REQ-API-05` `[x]`（v0.1）`BytesPublisher` / `BytesSubscriber` / `BytesView` / `Codec<T>`**
  - **无空洞原地借出 + 自动缩容**：支持 `auto loan = bpub.LoanBytes(max_cap); ... loan.Send(actual_len);`，自动退还尾部未使用字节，适配变长图像/H.264/H.265/音频与序列化帧。
  - **1 写 N 读真零拷贝**：`bsub.TryTakeView(&view)` / `TakeView(&view, timeout_ns)` 返回移动语义 RAII `BytesView`，多订阅者直接共享同一物理内存地址，且 `BytesView` 生命周期可安全长于 `Subscriber` 与 `Node`。
  - **可插拔序列化**：用户特化 `umx::Codec<MyType>` 后可直接调用 `bpub.PublishEncoded(msg)`（原地直编入 SHM + Shrink-on-Send，零中间缓冲拷贝）与 `bsub.TryTakeDecoded(&msg)`，无需绑定特定 IDL（兼容 Nanopb / Protobuf / FlatBuffers / MessagePack）。

### 2.6 QoS 策略与消息保鲜期

- **`REQ-API-06` `[x]`（v0.1 + v0.2 Step 1）QoS 契约与 `Lifespan` 过期过滤**
  - 支持通道级 `OverflowPolicy`（`kOverwriteOldest` 高频流 / `kRejectNew` 关键事件不静默丢弃）、`Durability`（`kTransientLocal` 晚加入拿最新状态 / `kVolatile`）、`Scope`（`kProcess` / `kMachine` / `kExportable`）与订阅端 `ConsumePolicy`（`kSequential` / `kLatest`）。
  - 支持订阅端保鲜期过滤 `sub.SetMaxAgeNs(ns)` 与 `sub.expired_count()`（覆盖 `Subscriber<T>` / `BytesSubscriber` / `RawSubscriber` 与纯 C11 ABI），自动跳过超过保鲜期的陈旧样本且不误触发看门狗刷新。

### 2.7 事件驱动调度（零线程 & 可选单线程）

- **`REQ-API-07` `[x]`（v0.1 + v0.2 Step 1）三合一 `EventLoop` + 动态整组 `OnGroupData` + `AsyncDispatcher`**
  - **零线程 `EventLoop`**：统一调度四种原语，支持 `Run()`（阻塞至 `Stop()`/`EINTR`）和 `RunOnce(timeout_ns)`（`timeout_ns == 0` 非阻塞轮询，可直接嵌入裸机/RTOS 主循环）：
    1. `OnData(sub, cb)`：支持 `Subscriber<T>`、`BytesSubscriber`、`RawSubscriber`，自动兼容单参 `(const T&)` 与双参 `(const T&, const SampleMeta&)` lambda；
    2. `OnDataWithDeadline(sub, deadline_ns, on_data, on_timeout)`：数据到达刷新倒计时，超时断流触发看门狗回调；
    3. `AddPeriodic(period_ns, cb)`：绝对时间相位对齐周期定时器，避免累计漂移；
    4. `OnGroupData(node, group, cb, opts)` / `OnGroupRawData(...)`：立即挂载已有子话题并周期热发现新增子话题，回调直接拿到 `(key, msg[, meta])` 或 `(info, raw_sub)`。
  - **生命周期安全 `Remove(handle)`**：回调内重入 `Remove` 自动延迟回收不死锁；外部线程调用 `Remove` 同步等待在途回调与内核等待退出，确保捕获的局部变量零 UAF。
  - **显式 `AsyncDispatcher`**：仅在用户显式 `Start(opts)`（可配 RTOS 栈大小）时启动单工作线程，析构/调用 `Stop()` 幂等回收。

### 2.8 极简一行便捷层（按需启用）

- **`REQ-API-08` `[x]`（v0.1）`<umx/easy.h>` 懒加载入口**
  - 一行 `umx::Publish(topic, msg)`、`umx::Read(topic, &out)`、`umx::WaitRead(topic, &out, timeout_ns)`（均零后台线程）。
  - 一行 `auto guard = umx::Subscribe(topic, cb)`（懒启动单共享 `AsyncDispatcher`，返回移动语义 RAII `SubscriptionGuard`，离开作用域同步摘除回调防悬垂引用）。
  - 独立编译单元按需链接；不引用则零全局状态、零线程、零 Flash/RAM 占用；支持 `umx::easy::Configure()` 与 `umx::easy::Shutdown()`。

### 2.9 嵌入式 / MCU / 仿真专用 API

- **`REQ-API-09` `[x]`（v0.1）静态零堆、可插拔分配器与虚拟时钟**
  - `node.RegisterStaticInline` / `RegisterStaticZeroCopy`：绑定调用方静态数组，通道零堆分配。
  - `umx::pal::SetAllocator(alloc, free)`：全局接管库内与 C ABI 句柄分配（对齐分配自动基于基础回调实现）。
  - `umx::pal::SetClockHook(fn)`：注入确定性虚拟时钟，支撑锁步仿真、离线回放与毫秒级确定性超时单测。

### 2.10 类型擦除旁路、纯 C11 ABI 与错误处理

- **`REQ-API-10` `[x]`（v0.1）类型擦除 `RawPublisher` / `RawSubscriber`**
  - 无需业务消息头文件即可按路径打开并自动识别 `InlineRing` 或 `ZeroCopyRing`，提供 `Info()` 自省、`TryTake`/`Take`（缓冲区不足返回 `UMX_ERR_NO_MEM` 并填写真实 `payload_len`）与 `TryTakeView`（零拷贝），支撑跨链路 Bridge、录制器与 CLI 工具。
- **`REQ-API-11` `[x]`（v0.1 + v0.2 Step 1）纯 C11 稳定 ABI 与无异常错误约定**
  - `<umx/umx_c.h>` 严格通过 `-std=c11 -Wall -Wextra -Werror`，提供完整 Node / 固定 PubSub / 变长零拷贝 Loan+View / Raw Sub / ListTopics / Lifespan 接口，便于 C 固件、Rust/Python FFI 绑定。
  - C++ 无异常句柄统一暴露 `valid()` / `explicit operator bool()` / `error()`；错误码严格区分可恢复运行态（`EMPTY`/`FULL`/`TIMEOUT`/`BUSY`/`CANCELED`）与硬契约错误（`TYPE_MISMATCH`/`QOS_MISMATCH`/`VERSION_MISMATCH`/`CORRUPTED`）；库内零私自 `printf`，仅通过 `umx_set_log_hook` 可选输出诊断日志。

### 2.11 跨链路桥接、Kafka 风格同话题混合订阅与三层类型序列化（v0.2 新增核心需求）

- **`REQ-API-12` `[x]`（v0.2 Step 5）跨物理链路桥接 API（`umx::link`）**
  - 用户通过极简 `ByteTransport`（`Write`/`Read`）对接 UART / SPI / TCP / UDP，零 OS 头文件侵入核心协议层。
  - 通过 `Bridge` 声明式配置 `ExportRule` / `ImportRule`（前缀 `Mount/Remap`、对称直落例外、按话题 `min_interval_ns` 限频、单路由可选 `reliable` ARQ 重传），以零隐式线程 `Poll()` 嵌入主循环或 `EventLoop`，实时暴露 `LinkStats`（收发帧数、CRC 错帧、COBS 重同步次数、丢包序号缺口、重传次数）。
- **`REQ-API-13` `[~]`（暂缓，后置至 v0.2 后期或 v0.3）轻量 RPC API（`Client<Req, Rep>` / `Server<Req, Rep>`）**
  - 遵循 4 条铁律：满队列 Fail-Fast（`UMX_ERR_BUSY`）绝不覆写排队请求；携带 `req_id` + `deadline_ns` 服务端过期直丢；严格按 `req_id` 匹配防迟到响应串台；At-Most-Once 不隐式自动重试。
- **`REQ-API-14` `[x]`（v0.2 Step 2）Kafka 风格同话题混合可靠度订阅、至少消费一次策略与消费者组**
  - **同话题混挂不同可靠度订阅者**：同一个 Topic 可同时挂载：
    - **`kBestEffort`（允许丢弃 / 绝不背压）**：如 debug 监听、可视化、可丢帧处理线程，不参与背压控制，落后时静默跳帧并累计 `dropped_count()`，**绝不阻塞发布者或其它订阅者**；
    - **`kStrict`（严格消费 / 参与背压）**：从订阅位置（`kFromCurrent` / `kFromLatest` / `kFromEarliest`）开始必须逐条收到，队列满时发布端返回 `UMX_ERR_FULL`，绝不覆写尚未消费的槽位（跨进程 `SIGKILL` 后自动通过 PID 存活探测释放背压）。
  - **补充保留策略（`RetentionPolicy`）**：支持 `kAtLeastOneConsumed`（每条消息在被至少一个订阅者/消费者组消费前不允许覆盖或提前回收）与 `kStrictSubscribersOnly`（只保护已注册的 `kStrict` 订阅者/组）。
  - **Kafka 风格消费者组（`ConsumerGroup`）**：支持在订阅时指定 `group_id`（`0` = 独立广播，非 `0` = 竞争消费者组）；同组多个订阅者通过 32-bit 无锁 CAS 竞争分摊消息（每条消息仅被组内一个 worker 消费），不同组之间各自独立收到完整消息流，且每个消费者组可独立配置 `kStrict` 或 `kBestEffort`。
- **`REQ-API-15` `[x]`（v0.2 Step 3）四层零宏类型分级与序列化架构（方案 1：核心零 IDL + C++17 零宏反射 + FlatBuffers 优先适配）**
  - **严格零宏原则**：不要求用户编写任何字段声明宏（如 `UMX_FIELDS`/`UMX_SERIALIZABLE`），用户照常编写原生 C++ `struct`，由编译器结合 C++17 `std::is_aggregate` + 结构化绑定自动完成成员遍历、递归类型检查与结构哈希计算。
  - **Tier 1 — 平凡 Wire-Safe POD**：经编译期递归成员扫描确认无隐蔽指针/函数指针后，直接走 `InlineRing` / `SnapshotPool` 零拷贝直传（支持进程内、跨进程 SHM 与跨系统链路）。
  - **Tier 2 — 可序列化非平凡类型（零宏自动反射）**：独立可选头文件 `<umx/codec_stl.h>` 开箱支持 `std::string`、`std::vector<T>`、`std::array<T,N>`、`std::optional<T>`、`std::pair`/`std::tuple`、`std::map`/`std::unordered_map`/`std::set`、C 数组及任意嵌套聚合 `struct`（最多 64 字段），紧凑小端二进制编码 + 递归结构 `TypeHash`，原地编入 `ZeroCopyRing` + Shrink-on-Send（MCU 不 `#include` 仍保持核心零 STL 依赖）。
  - **Tier 3 — 标准 IDL 一等适配（不自研私有 IDL；v0.2 优先内置 FlatBuffers）**：提供可选零拷贝适配器 `<umx/codec_flatbuffers.h>`（支持 `TypedBytesView<Table>` 基于 `BytesView` + `Verifier` 实现**读端 0 拷贝 0 `malloc`**，写端结合 `LoanBytes` + Shrink-on-Send；CMake 按需启用、零强制依赖）；`Codec<T>` 接口同时天然兼容 Nanopb / Protobuf 跨版本 OTA 演进与多语言互通。
  - **Tier 0 — 不可序列化非平凡/含指针类型**（含函数指针 `void(*)()`、成员函数指针、裸指针 `T*`、`std::function`、`std::shared_ptr`/资源句柄、含私有成员的非聚合封装类等）：
    - **编译期硬拦截**：即便外层是看似平凡的 POD 结构体（如 `struct { int id; void(*cb)(); }`），C++17 递归成员扫描也在编译期精准检出；尝试 `Scope::kMachine`/`kExportable` 或跨链路序列化时 `static_assert` 直接拒绝，杜绝跨进程悬垂指针/函数地址泄漏；
    - **进程/RTOS 内放行**：允许在 `Scope::kProcess`（`LocalTopic<T>` / `ObjectRing<T>`）内消费，完整支持非平凡 C++ 对象的原地构造、移动语义与确定性析构（`~T()`），并兼容多订阅者与丢弃/严格策略。

### 2.12 RTOS 省内存共享调度与可选 C++20 无栈协程（v0.2 / v0.3）

- **`REQ-API-16` `[x]`（v0.2 Step 6）RTOS 分级共享调度（`AsyncDispatcher` 增强 + 轻量 `umx_wq` 工作队列组件）**
  - **核心目标**：解决 RTOS 场景下“每个订阅/业务模块独占线程浪费栈内存”与“不希望在发布者上下文执行回调（防阻塞、防栈深污染、防死锁）”的矛盾；支持按实时性/优先级（如 High / Normal / Low）用 2~4 个固定共享线程承载全系统异步订阅与定时回调。
  - **现有调度增强**：扩展 `pal::ThreadOptions` 与 `AsyncDispatcherOptions`，支持配置线程优先级（`priority`）、线程名（`name`）与可选外部静态栈缓冲（`stack_buf`），便于分级创建多个 `AsyncDispatcher`。
  - **独立轻量工作队列组件（`components/umx_wq/`）**：仅依赖 `umx_pal`，提供 `WorkQueue`（优先级线程 + 侵入式就绪链表）、零堆分配的侵入式 `WorkItem`（支持 `ScheduleNow` / `ScheduleDelayed` 与同项合并去重 coalescing）以及极薄的 `SubWorkItem` 订阅适配层；发布者仅执行 O(1) 标记入队与唤醒，绝不执行业务回调，且允许 UMX 话题订阅、ISR 下半部、外设驱动与普通延时任务统一复用同一批优先级线程。
- **`REQ-API-17` `[ ]`（v0.3 / 可选扩展）可选 C++20 无栈协程适配层（`<umx/coro.h>`）**
  - **零侵入分层**：以完全可选的 Header-Only 适配层（`#if __cplusplus >= 202002L`）架设在 `EventLoop` / `WorkQueue` 之上，不改变核心库 C++14 + `-fno-exceptions -fno-rtti` + 纯 C11 ABI 基线，旧工具链 MCU 零影响。
  - **核心原语与典型场景**：提供 `Task<T>`、`co_await WaitNext(sub, timeout)`、`Delay(ns)`、`WhenAny` / `WhenAll`，面向多步骤顺序业务流/复杂状态机（自检、校准、OTA、配网）、带超时的异步话题 RPC 及低频等待型逻辑；将原本需独占数 KB 线程栈的顺序代码压缩为约 64B~256B 无栈协程帧，借用底层共享线程栈执行。
  - **RTOS 确定性约束**：支持通过 `promise_type::operator new / delete` 接入静态定长内存池实现 0 动态堆分配；完整兼容 `-fno-exceptions`（错误统一通过返回值/`umx_err` 传递）；提供 RAII 协程句柄确保取消/析构时同步摘除挂起 watcher 并确定性销毁协程帧。

---

## 三、核心数据面、SHM 与唤醒需求（`REQ-CORE`）

| 编号 | 状态 | 目标版本 | 需求描述 |
| :--- | :---: | :---: | :--- |
| **REQ-CORE-01** | `[x]` | v0.1 | 统一 `MemoryRegion`（`StaticRegion` / `HeapRegion` / 无 Daemon `ShmRegion`：`flock` 存活探测与孤儿自愈、`fallocate`/`F_PREALLOCATE` 防 `SIGBUS`）。 |
| **REQ-CORE-02** | `[x]` | v0.1 | `InlineRing` 定长无锁 SeqLock 环（2x 物理槽、`writer_pid` `ESRCH` 确定性 `SIGKILL` 恢复）。 |
| **REQ-CORE-03** | `[x]` | v0.1 | `ZeroCopyRing` 连续无空洞环形 `ByteArena`（消除固定分档内存空洞 + 自适应粒度单 32-bit 原子 CAS + **Shrink-on-Send** + `HeldTable` 跨进程 `SIGKILL` 租约与游标回收）。 |
| **REQ-CORE-04** | `[x]` | v0.1 | 跨进程与进程内 `ChannelWake`（Vyukov `Eventcount` 零 RMW 通知快路径 + Linux `futex` / 5.16+ `SYS_futex_waitv` + macOS `os_sync_wait_on_address` + RTOS 零堆桶锁条件变量 + `EINTR` -> `UMX_ERR_CANCELED`）。 |
| **REQ-CORE-05** | `[x]` | v0.2 Step 3 | **固定尺寸大内存原始帧零拷贝无阻塞通道（`FramePool` 模式）**：面向 720p/1080p/4K 原始图像等固定大尺寸帧，借鉴 `zeroring::LatestBuffer`（鸽巢原理 `N = MaxReaders + 2` 槽）与 `ChunkPool`（32-bit ABA 无锁空闲链表 + 跳过读者钉住槽位），支持 64B 对齐真零拷贝、1 写 N 读、慢读者长时持有单帧绝不阻塞发布者与快读者，并兼容跨进程 SHM + `HeldTable` `SIGKILL` 回收。 |
| **REQ-CORE-06** | `[x]` | v0.2 Step 3 | **进程内非平凡对象通道（`ObjectRing<T>`，仅 `Scope::kProcess`）**：支撑含函数指针、回调、非平凡对象的进程内/RTOS 内通信，支持 placement-new 构造与析构生命周期管理、`kBestEffort`/`kStrict` 混合订阅与消费者组，编译期锁死禁止跨进程/跨系统导出。 |
| **REQ-CORE-07** | `[x]` | v0.2 | **底层工程加固（吸收 `zeroring` 最新实践）**：单核 MCU `PauseOrYield()` / `SpinBackoffStep()` 防优先级反转；`CondVar::WaitUntilNs` 24 小时切片防 32-bit `time_t` 溢出；`InlineRing` 原子载荷读写采用 `__atomic_load_n`/`__atomic_store_n`；引入零同步 `SpscByteRing`（BipBuffer）供 `umx_link` 复用；ARM 交叉构建增加 `0 __atomic_*_8` 符号门禁。 |
| **REQ-CORE-08** | `[x]` | v0.2 Step 6 | **RTOS 多调度器定向唤醒（消除全局 `AnyWakeHub` 惊群）**：针对进程内/RTOS 同时运行多个不同优先级 `EventLoop` 的场景，优化 `wake.cc` 当前全局单 `AnyWakeHub` 广播机制，支持按调度组/等待者定向通知，避免高频话题发布无效唤醒无关或低优先级调度线程。 |

---

## 四、必测端到端业务场景与示例需求（`REQ-SCENARIO`，每次修改必须全量通过）

> **强制回归要求**：以下 5 类典型业务场景必须**同时**具备：
> 1. **自动化回归测试用例**（纳入 `tests/scenarios_test.cc`，随 `umx_test` 在每次改动的 ASan/LSan + TSan 回归中强制执行，覆盖边界、并发、阻塞隔离与异常退化）；
> 2. **可运行的完整示例代码**（置于 `examples/scenarios/`，随 `UMX_BUILD_EXAMPLES=ON` 持续编译并验证）。

| 编号 | 状态 | 场景名称 | 详细业务特征与强制验收点 |
| :--- | :---: | :--- | :--- |
| **REQ-SCENARIO-01** | `[x]` | **进程内日志收集** | 多线程并发产生日志（MPMC）写入进程内日志话题；同时挂载 **≥ 2 个订阅者**（如控制台输出 + 文件落盘）；完整验证**允许丢弃旧数据（`kOverwriteOldest`）**与**允许丢弃新数据（`kRejectNew` 写端不阻塞计数丢弃）**两种策略，互不阻塞、丢帧计数精确、0 泄漏 0 竞争。 |
| **REQ-SCENARIO-02** | `[x]` | **混合可靠性 Pub/Sub（关键指令严格消费 + 传感器可丢弃 + 同话题混挂/分组）** | 同一系统中覆盖：① 必须被严格消费的关键控制指令（0 丢帧、支持至少被一个订阅者消费过才回收）；② 高频传感器数据（允许丢旧帧、写端永不阻塞）；③ **同一话题**同时挂载 `kStrict` 订阅者、`kBestEffort` 订阅者与 Kafka 风格竞争消费者组，验证严格端 0 丢失、宽松端卡顿不影响发布者与严格端、同组负载均衡不重复消费。 |
| **REQ-SCENARIO-03** | `[x]` | **多路并发 MIC 音频流扇出** | 单路 MIC 持续发布 PCM 音频帧，同时挂载 **5 路独立消费线程**：① 降噪算法线程；② 录音线程；③ 翻译线程（高耗时慢处理）；④ 通话线程（低延迟敏感）；⑤ Debug 音频抓取线程（模拟随机卡顿/启停）。验收：**5 路互相隔离、互不影响、互不阻塞**，慢翻译或卡死 Debug 绝不阻塞 MIC 发布及降噪/通话低延迟通路，真零拷贝共享帧内存且各路独立统计丢帧。 |
| **REQ-SCENARIO-04** | `[x]` | **可变长视频流发布** | 发布 H.264/H.265 风格可变长帧（大尺寸 IDR 关键帧携带 `UMX_FLAG_KEYFRAME` + 小尺寸 P 帧 + `stamp_ns` PTS + `UMX_FLAG_EOS`）；走连续无空洞 `ZeroCopyRing`（`LoanBytes` + `Send(actual_len)` Shrink-on-Send）；验证无固定分块内存空洞、多订阅者零拷贝共享、晚加入订阅者按关键帧同步以及跨进程 SHM 播放。 |
| **REQ-SCENARIO-05** | `[x]` | **固定长度大内存图像原始帧发布** | 发布固定大尺寸 RAW 图像帧（如 720p/1080p RGB/NV12，数 MB 级、64B 对齐）；多消费者（实时预览 + 编码 + 慢速 AI 推理长时握住单帧）；验收：**真正零拷贝（跨线程/跨进程共享物理页、指针零复制）**，且慢推理线程长时间持有单帧时**绝不阻塞发布者与快消费者**，完整验证大帧压力与资源零泄漏。 |

---

## 五、跨物理链路 `umx_link` + `umx_bridge` 需求（`REQ-LINK`，v0.2）

| 编号 | 状态 | 目标版本 | 需求描述与验收标准 |
| :--- | :---: | :---: | :--- |
| **REQ-LINK-01** | `[x]` | v0.2 Step 5 | **抗 UART 丢包与噪声的帧协议**：COBS（`0x00` 定界）+ CRC-32C 校验 + 显式小端紧凑帧头（含单调 `link_seq`、`type_hash`、`encoding`、`sample_flags`、`source_id`、`stamp_ns`、`topic`、`payload`）；中途丢字节/截断/噪声时坏帧 100% 拦截且在下一 `0x00` 边界立即无损重同步。 |
| **REQ-LINK-02** | `[x]` | v0.2 Step 5 | **双模式交付（Best-Effort + 可选 ARQ）**：高频遥测默认 Best-Effort 不阻塞链路并精确统计 `rx_seq_gaps`；关键控制路由支持可选轻量 ARQ（`DATA` + `ACK` + 超时重传 + 接收端 `link_seq` 去重），在丢包串口上保证不丢不重。 |
| **REQ-LINK-03** | `[x]` | v0.2 Step 5 | **安全路由、防回环与限频**：默认仅导出 `Scope::kExportable` 话题；出口忽略带 `UMX_FLAG_REMOTE` 样本防回环风暴，入口自动打标 `UMX_FLAG_REMOTE`；支持前缀 `Mount/Remap`（含对称直落例外，适配双机同构代码如 TWS 左右耳）及按路由 `min_interval_ns` 限频节流。 |
| **REQ-LINK-04** | `[x]` | v0.2 Step 5 | **可插拔传输与随机 UART 丢包故障注入测试**：零 OS 头文件核心 `ByteTransport` + 内置 POSIX `FdTransport`(UART/Pipe/Socketpair)/`TcpTransport`/`UdpTransport`；单测内置确定性随机故障注入器（随机丢字节、随机丢整帧、突发丢包、随机位翻转/噪声、随机 1~N 字节碎片拆包/粘包），验证 0 坏帧漏入、重同步恢复与 ARQ 100% 可靠送达，并覆盖 Cortex-M3 QEMU。 |

---

## 六、免侵入 SHM 诊断 CLI 需求（`REQ-CLI`，v0.2 末期）

| 编号 | 状态 | 目标版本 | 需求描述与验收标准 |
| :--- | :---: | :---: | :--- |
| **REQ-CLI-01** | `[x]` | v0.2 Step 7 | 独立 `umx-cli` 可执行工具（受 `UMX_BUILD_TOOLS=ON` 与 `UMX_ENABLE_SHM=ON` 控制，零侵入业务进程、免业务头文件），支持 `list` / `info` / `hz` / `echo [--hex\|--ascii]` / `clean`（基于 `flock(LOCK_EX\|LOCK_NB)` 仅清理全员离线的孤儿 `.shm` 文件）。 |

---

## 七、远期需求池（`REQ-FUTURE`，v0.3+ / 1.0）

- **`REQ-FUTURE-01` `[~]`**：双通道轻量 RPC（`Client` / `Server`，当前按要求暂缓）
- **`REQ-FUTURE-02` `[ ]`**：内置零依赖动态容器 `umx::Pod` / `Variant`（8B TLV + 紧凑类型签名，支撑参数服务与免头文件反射）
- **`REQ-FUTURE-03` `[ ]`**：超大载荷分片链表（Scatter-Gather Slice Chain）
- **`REQ-FUTURE-04` `[ ]`**：多输入 DAG 确定性激活调度
- **`REQ-FUTURE-05` `[ ]`**：轻量共享参数表（Blackboard）+ SHM 滚动黑匣子（Flight Recorder）+ 延迟直方图
- **`REQ-FUTURE-06` `[ ]`**：非 POSIX 原生 RTOS PAL 后端（如纯原生 `pal_freertos.cc`、`UMX_SINGLE_THREADED` 无锁退化开关）
- **`REQ-FUTURE-07` `[ ]`**：Relacy 弱内存序穷举并发模型校验（覆盖 `InlineRing` / `ZeroCopyRing` / `SnapshotPool` / `ChannelWake`）

---

## 八、需求变更与补充记录（Changelog）

| 日期 | 变更内容 |
| :--- | :--- |
| 2026-12-02 | 初版建档：汇总 v0.1 已落地基线、补齐完整用户 API 使用需求（`REQ-API-01..13`）；记录 v0.2 顺序（Step 1 `Lifespan`+`OnGroupData` 已完成 -> `umx_link`+`umx_bridge` -> `umx-cli`；RPC 暂缓）。 |
| 2026-12-02 | 补充核心需求与必测场景：① 新增 `REQ-API-14`（Kafka 风格同话题混合 `kStrict`/`kBestEffort` 订阅者、`AtLeastOneConsumed` 策略与竞争消费者组）；② 新增 `REQ-API-15` & `REQ-CORE-06`（三层类型与序列化分级：平凡 POD / 可序列化 `vector`/`string` 等非平凡类型 / 含函数指针等不可序列化类型编译期限制为进程/RTOS 内消费）；③ 新增 `REQ-CORE-05` & `REQ-CORE-07`（吸收 `zeroring` 的 `LatestBuffer`/`ChunkPool` 大帧无阻塞零拷贝、`SpscByteRing` BipBuffer、单核 MCU `PauseOrYield`、`CondVar` 24h 分片与 `0 __atomic_*_8` 符号门禁）；④ 新增第四节 `REQ-SCENARIO-01..05`（进程内日志收集、指令+传感器混合可靠性、5 路并发 MIC 音频扇出、可变长视频流、定长大内存图像原始帧——要求全部落盘为常驻回归测试与示例）。 |
| 2026-12-02 | 补充 RTOS 省内存共享订阅调度与 C++20 无栈协程需求：① 新增 `REQ-API-16`（分级 `AsyncDispatcher` 线程属性增强 + 独立零堆 `umx_wq` 工作队列组件与 `SubWorkItem` 适配层）；② 新增 `REQ-API-17`（可选 Header-Only C++20 无栈协程适配层 `<umx/coro.h>`，兼容 `-fno-exceptions` 与静态内存池）；③ 新增 `REQ-CORE-08`（RTOS 多 `EventLoop` 定向唤醒，消除全局 `AnyWakeHub` 惊群）。 |
| 2026-12-02 | 敲定序列化与 IDL 架构决策（`REQ-API-15` & `REQ-NFR-01`）：确认项目支持 C++17（`-fno-exceptions -fno-rtti`）；采用方案 1（四层架构 + 严格零宏）——不要求用户手写任何字段声明宏，利用 C++17 `std::is_aggregate` + 结构化绑定自动反射聚合结构体与深层递归拦截指针/函数指针；不自研私有 IDL，v0.2 优先内置 FlatBuffers 零拷贝适配器（`<umx/codec_flatbuffers.h>` + `TypedBytesView`），核心库 `libumx.a` 继续保持 C++14/C++17 双兼容与纯 C11 ABI。 |
| 2026-12-03 | **UMX v0.2 全量需求交付与 4 平台验证完成**（Step 1~7 全部落地并验收通过）：`Lifespan`+`OnGroupData`、底层加固+Kafka 风格同话题混合可靠度/消费组、Mode C `FramePool`+四层零宏序列化/`ObjectRing<T>`、5 大常驻业务场景回归测试与示例、`components/umx_link/`（COBS+CRC32C+ARQ+随机 UART 故障注入）、`components/umx_wq/`+定向多 `EventLoop` 唤醒、以及 `umx-cli` 诊断工具。 |
