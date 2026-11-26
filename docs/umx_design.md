# UMX 架构设计文档（Design Baseline · v0.1+）

> **UMX（µ Message eXchange）** 是面向嵌入式、RTOS 与机器人系统的轻量级通信框架，统一覆盖 **线程内（InProc / RTOS）** 与 **跨进程（SHM / Linux & macOS）** 的 Pub/Sub、事件驱动与 RPC 通信。
>
> 首个全新发布版本为 **v0.1**（在 1.0 稳定版之前保持小步快跑、零历史包袱）。本文档是 `next` 分支的唯一设计基准（Source of Truth），记录核心取舍、不可违背的工程底线、开源参考来源与分步实施路线。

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
|     Mode B — ZeroCopyRing: 64B 描述符环 + 多级分档 ChunkPool       |
|                            (refcount + HeldTable，1 写 N 读零拷贝) |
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

## 4. 从知名开源中间件吸收的核心优秀设计

综合源码与规范调研（`iceoryx2`、`keel`、`rmw_axon`、`eCAL`、`zenoh`、`zenoh-pico`、`rmw_zenoh`、`cloudwego/shmipc-spec`、`PipeWire`、`D-Bus / GVariant`），以下设计确立为 UMX 演进基线：

### 4.1 SHM 数据面与无 Daemon 生命周期（v0.1 落地）
- **具名文件 + `mmap(MAP_SHARED)` 替代 `shm_open`**（兼容 macOS 与 Linux）：
  - Linux 放 `/dev/shm/umx/<domain>/<topic>.shm`（`tmpfs` 零磁盘 IO）；macOS 放 `/tmp/umx/<domain>/<topic>.shm`。避开 macOS `shm_open` 31 字节名长限制、不支持子目录与不支持 `flock` 的硬伤。
- **SHM 内一律采用相对基址偏移（Zero Raw Pointers）**（借鉴 `cloudwego/shmipc-spec`）：杜绝进程间虚拟地址不一致问题。
- **控制面与数据面彻底隔离**（借鉴 `PipeWire` & `eCAL`）：初始化/校验/自愈走慢路径 `flock(LOCK_EX)`，数据热路径 100% 无控制锁、零堆分配。
- **物理页预分配防 `SIGBUS`**（借鉴 `rmw_axon`）：Linux 用 `posix_fallocate`，macOS 用 `fcntl(F_PREALLOCATE)` + `ftruncate`，空间耗尽返回干净的 `UMX_ERR_NO_MEM`。
- **无 Daemon 崩溃探测与自愈**（借鉴 `iceoryx2`）：存活端点持有共享锁 `flock(LOCK_SH)`，崩溃（含 `SIGKILL`）后内核瞬时释放；新打开者通过 `flock(LOCK_EX | LOCK_NB)` 探测全员离线并安全重建陈旧 SHM；配合 `epoch` 跳过旧代残留数据。

### 4.2 静态契约与动态热状态分离（v0.1 落地，借鉴 `iceoryx2` / `shmipc-spec` / `rmw_zenoh`）
- **Immutable Contract Header**：`magic`、`protocol_version`、`capability_flags`、`type_hash`（基于字段/大小/对齐）、`payload_size`、`queue_depth`、`overflow_policy`、`durability`。首创者定死，后续 `open_or_create` 严格校验一致，不匹配立刻返回 `UMX_ERR_TYPE_MISMATCH` / `UMX_ERR_QOS_MISMATCH`。
- **Dynamic Hot Header**（独立缓存行防伪共享）：`write_gen`、`epoch`、`bell`、`waiter_count`、`last_publish_ns`、`active_pubs`、`active_subs`。

### 4.3 双模式载荷数据面与内置信封 `SampleHeader`（v0.1 落地，借鉴 `keel` / `iceoryx2` / `shmipc-spec`）
- **内置随路信封 `SampleHeader`（32B）**：业务数据不再强制手写 `timestamp`，每条消息自动携带 `seq`、`published_ns`、`stamp_ns`、`source_id`、`payload_len`、`flags`。
- **Mode A：`InlineRing`（定长小消息，如 IMU / 位姿 / 控制指令）**：
  - 槽内直存 `[SeqLock][SampleHeader][T]`，读端 100% 无锁拷贝，零引用计数开销，最适合高频控制与 MCU/RTOS。
- **Mode B：`ZeroCopyRing` + 多级分档 `ChunkPool`（大数据 & 变长音视频帧，如 RAW 图像、H.264/H.265 IDR/P 帧、PCM/AAC 音频）**：
  - **变长分档零碎片**（借鉴 `shmipc-spec`）：池内可配置单档大块（如 `8 × 6MB` 图像帧）或多级档位（如 `4KB × 64` + `64KB × 32` + `512KB × 16` 适配视频 P/I 帧混合流），`LoanBytes(need_size)` O(1) 选中最小匹配档位，提交时写入真实字节数 `actual_len <= capacity`；
  - **1 写 N 读真零拷贝**（借鉴 `keel` & `iceoryx2`）：环形队列仅传递 64B 描述符 `(chunk_offset, capacity, actual_len, tier)`，多个消费者（如编码、AI 推理、落盘、显示）直接通过 RAII `SampleView` 只读共享同一块 SHM 物理页，析构自动 `refcount - 1`；
  - **崩溃不泄漏**：每块带 `atomic<uint32_t> refcount` + `generation`（防 ABA），每端点在 `HeldTable` 登记当前持有的 chunk，若某消费者进程被 `SIGKILL`，由存活端通过 `flock` 探测死亡并自动归还其持有的所有 chunk 引用计数；
  - **覆写安全**：`OverwriteOldest` 挤出旧描述符时仅将旧 chunk `refcount - 1`，正在被慢消费者读取的图像帧绝不会被写端覆写撕裂。

### 4.4 消息可靠性、丢弃与背压策略（v0.1 落地，借鉴 `iceoryx2` / `keel` / `zenoh`）
- **Pub/Sub 高频流（默认）**：`OverflowPolicy::kOverwriteOldest` — 永不阻塞发布者，订阅端零开销精确累计 `dropped_count`。
- **Pub/Sub 关键事件**：`OverflowPolicy::kRejectNew` — 队列满时返回 `UMX_ERR_FULL`，绝不静默覆盖未消费关键指令；配合 `Durability::kTransientLocal` 支持晚加入订阅者拿到最新状态。
- **RPC 4 条铁律**（基于 `/@rpc/<name>/req` + `/@rpc/<name>/rep` 双内部通道）：
  1. 宁可 Fail-Fast 拒绝新请求（`UMX_ERR_BUSY`），绝不静默覆写排队中的旧请求；
  2. 每条请求携带 `req_id` + `deadline_ns`，服务端发现已过期直接丢弃不执行（防过载雪崩与过期控制指令误执行）；
  3. 响应严格按 `req_id` 匹配，客户端超时或取消后迟到响应静默丢弃；
  4. 底层保持 At-Most-Once 清晰语义，不对非幂等 RPC 做隐式自动重试。

### 4.5 跨进程唤醒与三合一事件循环（v0.1 落地，借鉴 `keel` / `shmipc-spec` / `iceoryx2`）
- **原子睡眠标志 + 合并唤醒（忙时 0 syscall）**：SHM Bell 原子计数器 + `waiter_count`（仅当存在正在休眠的接收端时才调用 Linux `futex` / macOS `os_sync_wait_on_address` 唤醒），再统一桥接到 `umx_ev`。
- **三合一 `EventLoop` / `WaitSet` 语义**（升级自现有 `umx_ev`）：
  - `OnData(sub, cb)`（Notification：数据到达触发）
  - `OnDataWithDeadline(sub, deadline_ns, cb, on_timeout)`（Deadline：数据到达或超时断流看门狗触发）
  - `AddPeriodic(period_ns, cb)`（Interval：绝对时间相位对齐周期定时器，防累计漂移）

### 4.6 保留命名空间约定、ABI 铁律与跨物理链路预留（v0.1 落地）
- **保留命名空间**（借鉴 `zenoh`）：业务话题 `/sensor/imu`；框架保留前缀 `/@sys/...`（监控/自省）与 `/@rpc/<service>/req|rep`（RPC 通道）。支持 `UMX_DOMAIN` 与 `UMX_SHM_DIR` 环境变量隔离，以及可配置文件权限（默认 `0600`，可配 `0660`/`0666`）。
- **跨进程 ABI 与 64B 对齐**：SHM 共享结构一律使用定宽整型（`uint32_t`/`uint64_t`，禁止 `size_t`/`long`/`bool`）+ `static_assert(sizeof/offsetof)`；`ChunkPool` 每个数据块 payload 起始地址强制 **64 字节对齐**（适配 Cache Line、NEON/AVX SIMD 与 FFmpeg/DMA）。
- **SHM 热路径 100% 禁止可死锁跨进程锁**：防止持锁进程被 `SIGKILL` 拖死整条通道（macOS 不支持 `PTHREAD_MUTEX_ROBUST`）。`InlineRing` 默认 SPMC / 无锁 CAS 预订；`ChunkPool` 空闲表采用无锁 Tagged Stack（`uint64_t = tag32 | idx32` 防 ABA）。
- **优雅退出与信号处理**：跨进程等待显式响应 `EINTR` 与 `umx_ev_loopbreak()`，保证 `SIGINT`/`SIGTERM` 可随时干净退出。
- **音视频关键帧标记**：`SampleHeader::flags` 预留 `UMX_FLAG_KEYFRAME`、`UMX_FLAG_EOS`、`UMX_FLAG_REMOTE`，`stamp_ns` 原生承载 PTS。
- **跨物理链路（网络 / 串口 UART / SPI）扩展预留**：
  - L2/L3 提供类型擦除的 **Raw 字节读写接口**，使外部 Bridge 无需知道任何业务结构体定义即可透明转发任意 Topic；
  - `SampleHeader` 内置 `source_id`（含 `node_id`）与 **`UMX_FLAG_REMOTE`** 标志位，双向跨链路桥接（MCU ↔ SoC ↔ 网络）天然防回环风暴；
  - 未来独立扩展库 `umx_link`（借鉴 `keel-micro`）在串口/SPI/UDP 上采用 COBS 帧定界 + CRC-16/32，复用 `topic_hash` + `type_hash` + `SampleHeader`，业务代码零改动。
- **纯 C 稳定 ABI + 薄 C++14 封装 + 零私自 `printf`**：
  - 核心全量提供纯 C ABI（便于纯 C 嵌入式、Python/Rust 绑定与 CLI）；
  - C++14 无异常句柄自带 `explicit operator bool()` + `error()`；错误码严格区分可恢复状态（`EMPTY`/`FULL`/`TIMEOUT`/`BUSY`）与硬契约错误（`TYPE_MISMATCH`/`QOS_MISMATCH`/`VERSION_MISMATCH`/`CORRUPTED`）；
  - 库内零 `printf`/`stderr`，仅留可选轻量 Log Hook 回调（默认静默）。
- **按需懒初始化极简层（`umx::Publish` / `umx::Read` / `umx::Subscribe`）**：
  - 构建在默认 `Node` + 懒启动 `AsyncDispatcher` 之上，提供单行发布、单行读取、单行回调订阅（返回 RAII `SubscriptionGuard` 防悬垂引用）；
  - 不调用时**零全局状态、零隐式后台线程**，绝不污染硬实时/RTOS 路径。

### 4.7 留给 v0.2+ 的进阶扩展（不阻塞 v0.1，架构已留好口子）
- **跨物理链路桥接库 `umx_link` / `umx_bridge`**（串口 UART / SPI / TCP / UDP，COBS + CRC 轻量帧协议，基于 v0.1 的 Raw 接口与 `UMX_FLAG_REMOTE` 防回环）；
- **超大数据分片链表（Scatter-Gather Slice Chain）**（借鉴 `cloudwego/shmipc-spec`：超过最大单档块时多块串链）；
- **轻量无堆分配动态容器 `umx::Pod` / `Variant`**（融合 `PipeWire spa_pod` 8B TLV 头 + `D-Bus / GVariant` 紧凑类型签名），用于参数服务、动态 RPC 与免头文件 CLI 自省；
- **多输入 DAG 确定性激活调度**（借鉴 `PipeWire` 共享 `Activation pending` 计数器）；
- **轻量共享参数表（Blackboard）** 与 **SHM 滚动黑匣子（Flight Recorder）+ 272 桶延迟直方图**（借鉴 `iceoryx2` & `keel`）；
- **原生 RTOS PAL 后端**（`pal_freertos.cc`、`UMX_SINGLE_THREADED` 无锁退化开关）。

---

## 5. v0.1 分步实施路线（每步先确认设计 → 最小实现 → macOS + Linux 双平台验收）

1. **Step 1 — 清理旧 uORB 包袱 + 极简 `umx_pal` (`pal_posix`) + `umx_ev` 收口到 PAL**
2. **Step 2 — 内存段抽象 (`MemoryRegion`：`StaticRegion` / `HeapRegion` / `ShmRegion`)**（含 `flock` 防竞态 + `fallocate`/`F_PREALLOCATE` 防 `SIGBUS` + `fork()` 跨进程并发测试）
3. **Step 3a — 定长无锁通道 `InlineRing`**（Immutable/Dynamic Header 分离 + `SampleHeader` 信封 + `type_hash` 校验 + `OverwriteOldest`/`RejectNew` + `dropped_count` + 跨进程 `fork()` 压测）
4. **Step 3b — 大/变长零拷贝通道 `ChunkPool` + `ZeroCopyRing`**（多级分档池 + 相对偏移空闲链表 + `refcount` + `HeldTable` + 图像/变长视频帧 1 写 N 读真零拷贝跨进程测试）
5. **Step 4 — 跨进程唤醒（SHM Bell + `waiter_count` + `futex`/`os_sync`）+ `flock` 崩溃自愈（含 `SIGKILL` 后自动归还 `HeldTable` 持有块测试）**
6. **Step 5 — L3 顶层 API（`Node` / `Publisher<T>` / `Subscriber<T>` / `BytesPublisher` / `BytesSubscriber` / 三合一 `EventLoop` / `AsyncDispatcher` + 纯 C API）**
7. **Step 6 — 基于双通道的轻量 RPC（`Client` / `Server`，含 `req_id` + `deadline_ns` + Fail-Fast + 进程内 & 跨进程双验证）**

---

## 6. 跨平台自动化验证矩阵

所有核心提交均在以下 4 平台验证矩阵下持续回归（Linux / Zephyr / NuttX 均托管在 `linux-dev` Lima VM 中，零硬件依赖、不污染 macOS 宿主机）：

| 平台 | 运行环境 | `UMX_ENABLE_SHM` | 验证重点 |
| :--- | :--- | :---: | :--- |
| **macOS (`arm64`)** | 宿主机原生（Clang ASan + TSan） | `ON` | 全量单测、SHM `F_PREALLOCATE`、`os_sync_wait_on_address`、跨进程 `fork` / `SIGKILL` |
| **Linux (`aarch64`)** | `linux-dev` Lima VM（Clang/GCC ASan + TSan） | `ON` | 全量单测、`/dev/shm` `posix_fallocate` 防 `SIGBUS`、`futex` 唤醒、跨进程 `fork` / `SIGKILL` |
| **Zephyr RTOS** | `linux-dev` + `qemu_cortex_m3`（ARM 交叉编译 + `CONFIG_POSIX_API=y`） | `OFF` | 验证 `umx_pal` / `umx_ev` / `InlineRing` / `ZeroCopyRing`（进程内）在真实 MCU + Zephyr POSIX 下的零异常/零 RTTI/低内存运行 |
| **NuttX RTOS** | `linux-dev` + `qemu-armv7a` / `rv-virt`（交叉编译 + 原生 POSIX） | `OFF` | 验证 `umx_pal` / `umx_ev` / `umx` 在 NuttX 原生 POSIX 调度器与时钟下的完整行为 |
