# UMX 架构设计文档（Design Baseline · v0.1+）

> **UMX（µ Message eXchange）** 是面向嵌入式、RTOS 与机器人系统的轻量级通信框架，统一覆盖 **线程内（InProc / RTOS）** 与 **跨进程（SHM / Linux & macOS）** 的 Pub/Sub、事件驱动与 RPC 通信。
>
> 首个全新发布版本为 **v0.1**（在 1.0 稳定版之前保持小步快跑、零历史包袱）。本文档是 `next` 分支的架构设计基准，配套的产品与用户 API 需求追踪总表见 [docs/requirements.md](requirements.md)。

---

## 1. 核心目标与断舍离（抛弃旧 uORB 历史包袱）

在 v0.1 从头构建时，彻底卸下 PX4 uORB 的历史包袱，只采用第一性原理下正确、极简的设计：

| 抛弃的旧设计 | 原因 | UMX v0.1 的新设计 |
| :--- | :--- | :--- |
| 全局单例 `DeviceMaster` + `UMX_DECLARE`/`DEFINE` 宏 + `instances[4]` 指针数组 | 将静态类型描述与进程内 `void*` 指针耦合，硬编码最多 4 实例，无法跨进程，测试间互相污染 | 显式 **`Node` / `Domain`** 对象；Topic 用**纯路径名**（如 `"/imu/0"`），支持多发布者与天然测试隔离 |
| Python2 时代 `.msg` + EmPy 代码生成器 | 强绑定构建系统、维护老旧、改动繁琐 | **内核零代码生成**：直接发送任意 `is_trivially_copyable && is_standard_layout` 的原生 C/C++ `struct`，编译期自动计算 `type_hash` |
| 进程内一套实现 + 跨进程外挂一套（两张皮） | 两套环、两套锁、两套状态机，语义易漂移 | **统一内存通道**：同一套无锁 `RingChannel` 算法，底层仅切换 `MemoryRegion`（`StaticRegion` / `HeapRegion` / `ShmRegion`） |
| 只能静默 `OverwriteOldest`，无 QoS | 无法区分高频流与关键事件，无法支撑可靠 RPC | 按通道显式配置 **QoS**：`OverflowPolicy`、`Durability`、`queue_depth` |
| `publish_once` / `copy_once` 未跟踪快捷 API | 引入 `has_untracked_*` 脏状态 | 统一使用明确的 **RAII 句柄**（`Publisher` / `Subscriber` / `Client` / `Server`） |
| 进程内起线程的 `tcp_topic_listener` | 侵入业务进程并引入后台线程 | SHM 模式下外部 CLI 直接只读 `mmap` 共享内存目录实现零侵入 `list` / `hz` / `echo` |

---

## 2. 不可违背的工程底线（RTOS + POSIX 双兼容）

1. **语言与编译约束**：
   - C++14、`-fno-exceptions -fno-rtti -Wall -Wextra` 零警告通过；
   - 核心库 **禁止使用 STL 动态容器与 `<chrono>` / `<iostream>`**（话题名用定长内联 `char[64]`，链表用侵入式链表，时间统一用 `uint64_t` 纳秒）。
2. **零隐式后台线程**：
   - `umx_ev`、`RingChannel`、`Node`、`EventLoop` 自身**不创建任何隐式线程**；
   - 支持单线程 `SpinOnce()` 嵌入裸机/RTOS 主循环；需要异步工作线程时由用户显式构造并 `Start()` `AsyncDispatcher`。
3. **两层严格隔离的平台适配策略（架构第 1 天立边界，原生 RTOS 后端按需后补）**：
   - **L2/L3 核心代码零 OS 头文件**（禁止 `#include <pthread.h>`、`<sys/mman.h>`、`<unistd.h>`、`<sys/file.h>`）。
   - **必选层 `components/umx_pal/` 或 `src/pal/`（5 个极简原语，零虚函数）**：`Mutex`、`CondVar`、`MonotonicTimeNs()`、`Allocator`、`ThreadYield()`。
     - `pal_posix.cc` **仅依赖 `<pthread.h>`、`<time.h>`、`<sched.h>`、`<stdlib.h>`**，一套源码直接通吃 **Linux、macOS、NuttX、Zephyr (`CONFIG_POSIX_API`)、RT-Thread POSIX**。
     - 未来需要纯原生 FreeRTOS 时，仅需新增一个 ~150 行 `pal_freertos.cc`，`umx_ev` 与 `umx` 同时点亮。
   - **可选层 `src/shm/`（受 CMake 选项 `UMX_ENABLE_SHM=ON/OFF` 控制）**：
     - 仅在具备 MMU 的 POSIX 系统（Linux / macOS）开启，封装 `mmap` / `flock` / `fallocate` / `futex` / `os_sync_wait_on_address`；
     - MCU / RTOS 关闭 `UMX_ENABLE_SHM=OFF` 即可零依赖编译。
4. **`pal_posix` 通吃 5 平台必须守住的 4 条规则**：
   - 显式 `pthread_mutex_init` / `pthread_cond_init` 与 `destroy`（不依赖 `PTHREAD_MUTEX_INITIALIZER`，兼容 Zephyr 句柄式 pthread 实现）；
   - 条件变量超时时钟源隔离：Linux / NuttX / Zephyr 用 `pthread_condattr_setclock(CLOCK_MONOTONIC)`，macOS 用 `pthread_cond_timedwait_relative_np()`；
   - 仅用标准 `CLOCK_MONOTONIC`（不用 `CLOCK_MONOTONIC_RAW`）；
   - 显式 `#include <sched.h>` 调用 `sched_yield()`。

---

## 3. 四层整体架构蓝图

```text
+-------------------------------------------------------------------+
| L3+: 极简便捷层（可选懒初始化 Facade，按需启用）                    |
|      umx::Publish(topic, msg) · umx::Read(topic, msg)             |
|      auto guard = umx::Subscribe<T>(topic, cb) (懒启动后台监听)    |
+-------------------------------------------------------------------+
| L3: 通信模式层（强类型 C++14 + 纯 C 稳定 ABI）                      |
|     Node · Publisher<T> / Subscriber<T> (定长结构)                 |
|     BytesPublisher / BytesSubscriber (大/变长图像、音视频零拷贝)   |
|     Raw 字节透明读写接口 (支撑免类型的跨链路 Bridge / CLI)          |
|     Client / Server (RPC) · EventLoop (0 线程) · AsyncDispatcher  |
+-------------------------------------------------------------------+
| L2: 统一无锁通道层（进程内 & 跨进程 100% 同代码）                    |
|     Immutable Header (magic/ver/caps/mode/type_hash/qos/layout)   |
|     Dynamic Hot Header (独立缓存行: write_gen/epoch/bell/waiters)  |
|     Mode A — InlineRing:   SeqLock + SampleHeader + 定长 T         |
|     Mode B — ZeroCopyRing: 64B 描述符环 + 连续无空洞环形 ByteArena  |
|                            (Shrink-on-Send + refcount + HeldTable) |
+-------------------------------------------------------------------+
| L1: 平台内存、唤醒与存活原语（极薄可替换层）                         |
|     PAL (必选):    Mutex / CondVar / Clock / Allocator / Yield    |
|     Region:       StaticRegion | HeapRegion | ShmRegion (可选)    |
|     Wake (IPC):   SHM Bell + 睡眠标志合并唤醒 (futex / os_sync)   |
|     Alive (IPC):  无 Daemon flock 存活探测与孤儿自愈                |
+-------------------------------------------------------------------+
| L0: 通用事件底座 umx_ev（独立零依赖，基于 PAL）                     |
+-------------------------------------------------------------------+
```

---

## 4. 从知名开源与自研中间件吸收的核心优秀设计

综合源码与规范调研（`iceoryx2`、`keel`、`rmw_axon`、`eCAL`、`zenoh`、`zenoh-pico`、`rmw_zenoh`、`cloudwego/shmipc-spec`、`PipeWire`、`D-Bus / GVariant` 以及本地 `zeroring`、`ulog`），以下设计确立为 UMX 演进基线：

### 4.1 SHM 数据面与无 Daemon 生命周期（v0.1 落地）
- **具名文件 + `mmap(MAP_SHARED)` 替代 `shm_open`**（兼容 macOS 与 Linux）：
  - Linux 放 `/dev/shm/umx/<domain>/<topic>.shm`（`tmpfs` 零磁盘 IO）；macOS 放 `/tmp/umx/<domain>/<topic>.shm`。避开 macOS `shm_open` 31 字节名长限制、不支持子目录与不支持 `flock` 的硬伤。
- **SHM 内一律采用相对基址偏移（Zero Raw Pointers）**（借鉴 `cloudwego/shmipc-spec`）：杜绝进程间虚拟地址不一致问题。
- **控制面与数据面彻底隔离**（借鉴 `PipeWire` & `eCAL`）：初始化/校验/自愈走慢路径 `flock(LOCK_EX)`，数据热路径 100% 无控制锁、零堆分配。
- **物理页预分配防 `SIGBUS`**（借鉴 `rmw_axon`）：Linux 用 `posix_fallocate`，macOS 用 `fcntl(F_PREALLOCATE)` + `ftruncate`，空间耗尽返回干净的 `UMX_ERR_NO_MEM`。
- **无 Daemon 崩溃探测与自愈**（借鉴 `iceoryx2`）：存活端点持有共享锁 `flock(LOCK_SH)`，崩溃（含 `SIGKILL`）后内核瞬时释放；新打开者通过 `flock(LOCK_EX | LOCK_NB)` 探测全员离线并安全重建陈旧 SHM；配合 `epoch` 跳过旧代残留数据。

### 4.2 静态契约与动态热状态分离（v0.1 落地，借鉴 `iceoryx2` / `shmipc-spec` / `rmw_zenoh` / `zeroring`）
- **Immutable Contract Header**：`magic`、`protocol_version`、`capability_flags`、`encoding`（`RawPod` / `RawBytes` / `FlatBuffers` / `Protobuf` / `UmxPod`）、`scope`、`type_hash`（基于字段/大小/对齐）、`payload_size`、`queue_depth`、`overflow_policy`、`durability`。首创者定死，后续 `open_or_create` 严格校验一致，不匹配立刻返回 `UMX_ERR_TYPE_MISMATCH` / `UMX_ERR_QOS_MISMATCH`。
- **Dynamic Hot Header（128B 缓存行隔离）**：兼顾 Apple Silicon (`128B` Cache Line) 与 x86/ARM (`64B` Cache Line) 零伪共享，存放 `write_gen`、`epoch`、`bell`、`waiters`、`last_publish_ns`、`active_pubs`、`active_subs`（发布端可通过 `SubscriberCount()` 实现无订阅者暂停编码/采集的按需省电）。
- **乱序启停与崩溃无缝重连（Order-Independent Startup & Seamless Reconnect）**：订阅者可先于发布者启动并 `open_or_create` 等待；发布者崩溃重启时递增 `epoch`，已有订阅者无需重建句柄即可自动切入新 `epoch` 继续接收。

### 4.3 双模式载荷数据面与内置信封 `SampleHeader`（v0.1 落地，借鉴 `zeroring` / `keel` / `iceoryx2` / `rmw_axon`）
- **内置随路信封 `SampleHeader`（32B）**：业务数据不再强制手写 `timestamp`，每条消息自动携带 `seq`、`published_ns`、`stamp_ns`、`source_id`、`payload_len`、`flags`。
- **Mode A：`InlineRing`（定长小消息，如 IMU / 位姿 / 控制指令）**：
  - 槽内直存 `[SeqLock][SampleHeader][T]`，读端 100% 无锁拷贝，零引用计数开销，最适合高频控制与 MCU/RTOS。
- **Mode B：`ZeroCopyRing` + 连续无空洞环形 `ByteArena`（大数据 & 变长流，如 RAW 图像、H.264/H.265 IDR/P 帧、PCM/AAC 音频、Protobuf/FlatBuffers）**：
  - **连续按需切分零空洞 + 原地编码自动缩容（Shrink-on-Send）**（演进自 `zeroring::MpmcVarSlotRing`）：不划死固定块档位，所有变长/大帧在 `2^K` 连续环形字节池内按实际粒度紧挨分配；当写端先 `LoanBytes(max_cap)` 原地编码再 `Send(actual_len)` 时，若无后续并发写者抢占，单次 CAS 直接回退 `arena_head` 退还尾部余量，彻底消除固定分块造成的内存空洞；池尾不足时自动绕回 `offset = 0` 保证单段连续指针；
  - **1 写 N 读真零拷贝**（借鉴 `keel` & `iceoryx2`）：描述符环仅传递 64B 描述符 `(payload_offset, capacity, actual_len, claimed_granules)`，多个消费者直接通过只读 RAII `SampleView` 共享同一段 SHM 物理内存，析构递减 `lease_state` 引用计数并按 FIFO 批量推进 `arena_tail`；
  - **崩溃不泄漏**：每个描述符带 32-bit `(gen16 << 16) | (ring_bit | active_readers)`，每端点在 `HeldTable` 独立缓存行登记当前持有的租约与 `owner_id`；若某消费进程被 `SIGKILL`，存活端自动探测死亡并回收残留租约与背压游标，防止单帧永久卡死 `arena_tail`；
  - **覆写安全**：`OverwriteOldest` 淘汰旧帧时仅摘除无活跃读者的描述符，正在被 `SampleView` 读取的物理字节区间绝不会被写端覆写撕裂（消费者遵循流式“用完即释放 `SampleView`”原则）。

### 4.4 消息可靠性、丢弃与背压策略（v0.1 落地，借鉴 `iceoryx2` / `keel` / `zenoh`）
- **Pub/Sub 高频流（默认）**：`OverflowPolicy::kOverwriteOldest` — 永不阻塞发布者，订阅端零开销精确累计 `dropped_count`。
- **Pub/Sub 关键事件**：`OverflowPolicy::kRejectNew` — 队列满时返回 `UMX_ERR_FULL`，绝不静默覆盖未消费关键指令；配合 `Durability::kTransientLocal` 支持晚加入订阅者拿到最新状态。
- **RPC 4 条铁律**（基于 `/@rpc/<name>/req` + `/@rpc/<name>/rep` 双内部通道）：
  1. 宁可 Fail-Fast 拒绝新请求（`UMX_ERR_BUSY`），绝不静默覆写排队中的旧请求；
  2. 每条请求携带 `req_id` + `deadline_ns`，服务端发现已过期直接丢弃不执行（防过载雪崩与过期控制指令误执行）；
  3. 响应严格按 `req_id` 匹配，客户端超时或取消后迟到响应静默丢弃；
  4. 底层保持 At-Most-Once 清晰语义，不对非幂等 RPC 做隐式自动重试。

### 4.5 跨进程唤醒、底层并发优化与三合一事件循环（v0.1 落地，借鉴 `keel` / `zeroring` / `ulog` / `iceoryx2`）
- **Vyukov `Eventcount` 零 RMW 通知快路径**（借鉴 `zeroring`）：写端发布后经内存屏障先做 `waiters.load(relaxed) == 0` 快路径判断，无人休眠时**零原子 RMW、不污染缓存行、0 syscall**；仅当存在休眠等待者时才递增 Bell 并调用 Linux `futex` / macOS `os_sync_wait_on_address` 唤醒，统一桥接到 `umx_ev`。
- **微架构级队列与退避优化**（借鉴 `zeroring` & `ulog`）：
  - `umx_pal` 提供跨架构 `CpuRelax()`（ARM `yield` / x86 `pause`）与可注入虚拟时钟钩子 **`SetClockHook()`**（支撑离线回放、10x 加速锁步仿真与毫秒级确定性超时单测）；
  - 自旋退避采用 `(spins & 31) == 0` 周期检查 deadline，消除自旋热路径上的 `clock_gettime()` 开销，并避免超核数过度 `yield()`；
  - `RejectNew` 满队列检查缓存本地对端水位（`cached_tail`）+ Early Capacity Precheck；`Loan` 放弃提交采用最高位 `DISCARDED` 标记无痛跳过。
- **三合一 `EventLoop` / `WaitSet` 语义**（升级自现有 `umx_ev`）：
  - `OnData(sub, cb)`（Notification：数据到达触发）
  - `OnDataWithDeadline(sub, deadline_ns, cb, on_timeout)`（Deadline：数据到达或超时断流看门狗触发）
  - `AddPeriodic(period_ns, cb)`（Interval：绝对时间相位对齐周期定时器，防累计漂移）

### 4.6 命名空间、契约声明、多发布者与跨物理链路预留

- **结构体与话题契约解耦（零代码生成器）**：
  - 业务数据结构使用原生 C/C++ `trivially_copyable && standard_layout` `struct`，与话题名、QoS 完全解耦；
  - 正式项目可在公共头文件中用 **`constexpr umx::Topic<T>`** 集中汇总话题契约（路径 + 类型 + 默认 QoS + 作用域），兼得 PX4 式的全局总览、编译期防拼错与零构建脚本；模块私有话题也可直接传路径字符串 + 原生 `struct` 即写即用；
  - `type_hash` 默认在编译期结合 `sizeof(T)` + `alignof(T)` + 规范化类型名自动生成，同时支持 SFINAE 自动识别可选 `kSchemaVersion` / `kFields` 实现强契约校验。
- **两类多发布者场景的正交覆盖**：
  - **多物理实体同类数据（多电机、多温度传感器、多冗余 IMU）**：使用 **`constexpr umx::TopicGroup<T>`**（如 `kImu[0..N]`、`kTemp["cpu"]`、`kTemp["battery"]`），底层为每个实体分配物理独立子路径通道（零硬编码上限、不抢编号、独立快照、独立丢帧计数、独立 `Deadline` 看门狗、SPMC 零写竞争）；配合 `ListTopics(prefix)` 与整组汇聚订阅；
  - **多来源汇总事件流（系统告警、全机日志、RPC 请求入口）**：单 Topic 支持无锁 MPMC（Disruptor 式 `fetch_add` 预订，零跨进程写锁防 `SIGKILL` 死锁），通过 `SampleHeader::source_id` 精确区分来源。
- **跨设备职责边界（`Scope` + `Bridge Mount/Remap`）**：
  - **发布方只定“权限上限（`Scope`）”**：`kProcess`（仅进程内）、`kMachine`（默认，仅本机 SHM，严禁外泄）、`kExportable`（允许被外部 Bridge 导出）；
  - **`Bridge` 负责“路由、限频与挂载改名（`mount / remap`）”**：如 TWS 左右耳跑 100% 相同业务代码，各自发 `/battery/status (kExportable)`，对端入口 Bridge 统一按前缀自动挂载到 `/peer/battery/status`（支持对称全局话题如 `/audio/anc_mode` 例外直落），彻底消除多端视角耦合与回环风暴。
- **保留命名空间与多环境隔离**（借鉴 `zenoh`）：
  - 业务话题 `/sensor/imu`；框架保留前缀 `/@sys/...`（监控/自省）与 `/@rpc/<service>/req|rep`（RPC 通道）；
  - 支持 `UMX_DOMAIN` 与 `UMX_SHM_DIR` 环境变量隔离，以及可配置文件权限（默认 `0600`，可配 `0660`/`0666`）。
- **跨进程 ABI、64B 对齐与零信任边界检查（Zero-Trust SHM Bounds Check）**：
  - SHM 共享结构一律使用定宽整型（`uint32_t`/`uint64_t`，禁止 `size_t`/`long`/`bool`）+ `static_assert(sizeof/offsetof)`；
  - `ZeroCopyRing` 的 `ByteArena` 默认支持 **64 字节对齐**载荷起始地址（适配 Cache Line、NEON/AVX SIMD 与 FFmpeg/DMA，MCU 可配 8B 对齐）；
  - SHM 热路径 100% 禁止可死锁跨进程锁，且**核心无锁原子变量一律限制在 32-bit（`std::atomic<uint32_t>` / 指针原子，禁止 `std::atomic<uint64_t>`）**，确保在无 64 位原子指令的 32-bit ARMv7-M（Cortex-M3）与 RISC-V MCU 上原生单指令无锁运行（`ZeroCopyRing` 采用自适应粒度将 `(head_granule_19b << 13) | prod_seq_13b` 打包进单个 32-bit 原子 CAS）；
  - **读端绝不盲信 SHM 中的偏移与长度**：每次读取 `actual_len`、`payload_offset`、`capacity`、`slot_idx` 均做 O(1) 边界校验，非法值直接返回 `UMX_ERR_CORRUPTED`，防止单进程写坏内存引发全机连锁 `SIGSEGV`。
- **跨系统消息序列化分层策略（核心零重型依赖 + 可插拔 `Codec`）**：
  - **层级 1 — 同字节序 Wire-Safe POD 直传（覆盖 95% ARM MCU ↔ ARM64 Linux ↔ x86_64 实时控制流）**：遵守“定宽基础类型 + 无隐式空洞（`sizeof(T) == 字段总和`）+ 小端序”，本地与跨物理链路均 **0 编解码开销**直传；`SampleHeader::flags` 预留字节序标记位应对极端异构端序；
  - **层级 2 — 可插拔 `Codec<T>` 特征层（面向跨版本演进、变长字符串/数组、App/云端异构语言）**：核心库不绑死 Protobuf/FlatBuffers，仅在 Immutable Header 预留 1B `encoding` 标识，并在 `BytesPublisher`（`Loan` 原地直编进 SHM，少一次中间拷贝）/ `SampleView`（FlatBuffers 可直接零拷贝读取）之上提供极薄 `Codec` 模板对接 **Nanopb / FlatBuffers / Protobuf / MessagePack**；
  - **层级 3 — 内置零依赖轻量 `umx::Pod`（v0.3+）**：面向不想引入第三方 IDL 的嵌入式动态参数与免头文件反射。
- **优雅退出、媒体关键帧与跨物理链路口子**：
  - 跨进程等待显式响应 `EINTR` 与 `umx_ev_loopbreak()`，保证 `SIGINT`/`SIGTERM` 随时可优雅退出；
  - `SampleHeader::flags` 预留 `UMX_FLAG_KEYFRAME`、`UMX_FLAG_EOS`、`UMX_FLAG_REMOTE`，`stamp_ns` 原生承载 PTS；
  - L2/L3 提供类型擦除的 **Raw 字节读写接口**，使外部 `Bridge`（串口 UART / SPI / TCP / UDP）无需业务头文件即可转发任意 Topic，配合 `UMX_FLAG_REMOTE` 与 `source_id` 防回环。
- **纯 C 稳定 ABI + 薄 C++14 封装 + 按需极简层**：
  - 核心全量提供纯 C ABI；C++14 无异常句柄自带 `explicit operator bool()` + `error()`；
  - 严格区分可恢复状态（`EMPTY`/`FULL`/`TIMEOUT`/`BUSY`）与硬契约错误（`TYPE_MISMATCH`/`QOS_MISMATCH`/`VERSION_MISMATCH`/`CORRUPTED`）；库内零私自 `printf`，仅提供可选 Log Hook 回调（默认静默）；
  - 可选懒初始化便捷层（`umx::Publish` / `umx::Read` / `umx::Subscribe` 返回 RAII `SubscriptionGuard`），不调用时零全局状态、零后台线程。

---

## 5. 分期优先级规划（v0.1 必做 vs v0.2 扩展 vs v0.3+ 远期）

> **切分原则**：所有影响底层内存布局与 ABI 的字段（`SampleHeader`、`Scope`、`protocol_version`、`capability_flags`、64B 对齐、Raw 接口、PAL 边界）在 **v0.1 一次性定死**，保证后续扩展零返工、零破坏。

### 第一期：v0.1（MVP 必做，跑通核心闭环）
1. **Step 1 — 清理旧包袱 + `umx_pal`（`pal_posix` 通吃 5 平台）+ `umx_ev` 收口到 PAL**（+ macOS / Linux + QEMU Zephyr / NuttX 早期底座验证）
2. **Step 2 — 内存段抽象 `MemoryRegion`**（`StaticRegion` / `HeapRegion` / `ShmRegion`：`flock` 防竞态 + `fallocate`/`F_PREALLOCATE` 防 `SIGBUS` + `UMX_DOMAIN`/`UMX_SHM_DIR` + `fork()` 跨进程测试）
3. **Step 3a — 定长无锁通道 `InlineRing`**（Immutable/Dynamic Header 分离 + 32B `SampleHeader` + `type_hash` + `Scope` + `OverwriteOldest`/`RejectNew` + `TransientLocal`/`Volatile` + `dropped_count` + 无锁 MPMC `fetch_add`）
4. **Step 3b — 大/变长零拷贝通道 `ZeroCopyRing` + 连续无空洞环形 `ByteArena`**（64B 对齐 + 单 32-bit 原子 CAS + 原地编码 Shrink-on-Send + `refcount`/`HeldTable` + 1 写 N 读真零拷贝跨进程测试）
5. **Step 4 — 跨进程唤醒与崩溃自愈**（SHM Bell + `waiter_count` + Linux `futex` / macOS `os_sync` + `EINTR` 优雅退出 + `flock` 无 Daemon 探测 + `SIGKILL` 自动归还 `HeldTable` 持有块）
6. **Step 5 — L3/L3+ 顶层 API**（`Node` / `Topic<T>` / `TopicGroup<T>` + `ListTopics` / `Publisher<T>` / `Subscriber<T>` / `BytesPublisher` / `BytesSubscriber` / Raw 字节接口 / 三合一 `EventLoop` / `AsyncDispatcher` + 纯 C 稳定 ABI + 懒初始化单行 `Publish`/`Read`/`Subscribe`）

### 第二期：v0.2（基于 v0.1 零破坏增量扩展）
- **双通道轻量 RPC（`Client` / `Server`）**：基于 `/@rpc/<service>/req|rep`，`req_id` + `deadline_ns` 过期丢弃 + 满队列 Fail-Fast + 进程内/跨进程透明；
- **动态整组热汇聚订阅（`EventLoop::OnGroupData`）**与 **消息保鲜期（`Lifespan` 过期过滤）**；
- **跨物理链路桥接库 `umx_link` / `umx_bridge`**：串口 UART / SPI / TCP / UDP（COBS + CRC 轻量帧协议，发送缓冲可采用 `zeroring`/`ulog` 的 BipBuffer 连续变长环），消费 v0.1 的 Raw 接口、`Scope::kExportable`、`UMX_FLAG_REMOTE` 与 `Mount/Remap` 规则；
- **免侵入 SHM 诊断 CLI**：`umx list` / `umx hz` / `umx echo`（只读 mmap SHM 目录）。

### 第三期：v0.3+ / 1.0（进阶演进）
- **轻量无堆分配动态容器 `umx::Pod` / `Variant`**（融合 `PipeWire spa_pod` 8B TLV 头 + `D-Bus / GVariant` 紧凑类型签名），支撑参数服务、动态 RPC 与免头文件 CLI 反射；
- **超大载荷分片链表（Scatter-Gather Slice Chain）**（借鉴 `shmipc-spec`）；
- **多输入 DAG 确定性激活调度**（借鉴 `PipeWire` 共享 `Activation pending` 计数器）；
- **轻量共享参数表（Blackboard）** 与 **SHM 滚动黑匣子（Flight Recorder）+ 272 桶延迟直方图**（借鉴 `iceoryx2` & `keel`）；
- **非 POSIX 原生 RTOS PAL 后端**（如纯原生 `pal_freertos.cc`、`UMX_SINGLE_THREADED` 无锁退化开关）。

---

## 6. 跨平台自动化验证矩阵

所有核心提交均在以下 4 平台验证矩阵下持续回归（Linux / Zephyr / NuttX 均托管在 `linux-dev` Lima VM 中，零硬件依赖、不污染 macOS 宿主机）：

| 平台 | 运行环境 | `UMX_ENABLE_SHM` | 验证重点 |
| :--- | :--- | :---: | :--- |
| **macOS (`arm64`)** | 宿主机原生（Clang ASan + TSan） | `ON` | 全量单测、SHM `F_PREALLOCATE`、`os_sync_wait_on_address`、跨进程 `fork` / `SIGKILL` |
| **Linux (`aarch64`)** | `linux-dev` Lima VM（Clang/GCC ASan + TSan） | `ON` | 全量单测、`/dev/shm` `posix_fallocate` 防 `SIGBUS`、`futex` 唤醒、跨进程 `fork` / `SIGKILL` |
| **Zephyr RTOS** | `linux-dev` + `qemu_cortex_m3`（ARM 交叉编译 + `CONFIG_POSIX_API=y`） | `OFF` | 验证 `umx_pal` / `umx_ev` / `InlineRing` / `ZeroCopyRing`（进程内）在真实 MCU + Zephyr POSIX 下的零异常/零 RTTI/低内存运行 |
| **NuttX RTOS** | `linux-dev` + `qemu-armv7a` / `rv-virt`（交叉编译 + 原生 POSIX） | `OFF` | 验证 `umx_pal` / `umx_ev` / `umx` 在 NuttX 原生 POSIX 调度器与时钟下的完整行为 |

### 硬性非功能验收红线（Budget & Redlines）
- **零外部运行时依赖**：核心库 0 第三方库依赖（POSIX 下仅链接系统 `pthread`）；
- **MCU 裁剪体积预算**：`UMX_ENABLE_SHM=OFF` 静态核心代码段 `.text` **< 20 KB**，数据面热路径 **0 字节堆分配**；
- **端到端延迟预算**：进程内小消息读写 **< 1 µs**；跨进程 SHM 唤醒 **< 10 µs**（忙时/自旋 **< 1 µs**）。
