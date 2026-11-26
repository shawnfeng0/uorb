# UMX 1.0 架构设计文档（Design Baseline）

> **UMX（µ Message eXchange）** 是面向嵌入式、RTOS 与机器人系统的轻量级通信框架，统一覆盖 **线程内（InProc / RTOS）** 与 **跨进程（SHM / Linux & macOS）** 的 Pub/Sub、事件驱动与 RPC 通信。
>
> 本文档是 `next` 分支上 **UMX 1.0 从零重构** 的唯一设计基准（Source of Truth），记录核心取舍、不可违背的工程底线、参考借鉴来源与分步实施路线，确保后续每一步实现前后一致、不偏离初心。

---

## 1. 核心目标与断舍离（抛弃旧 uORB 历史包袱）

在 1.0 发布前，彻底卸下 PX4 uORB 的历史包袱，只采用第一性原理下正确、极简的设计：

| 抛弃的旧设计 | 原因 | UMX 1.0 的新设计 |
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
3. **两层严格隔离的平台适配策略（架构第 1 天立边界，RTOS 原生后端按需后补）**：
   - **L2/L3 核心代码零 OS 头文件**（禁止 `#include <pthread.h>`、`<sys/mman.h>`、`<unistd.h>`、`<sys/file.h>`）。
   - **必选层 `src/pal/`（5 个极简原语，零虚函数）**：`Mutex`、`CondVar`、`MonotonicTimeNs()`、`Allocator`、`ThreadYield()`。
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
| L3: 通信模式层（强类型 C++14 + 纯 C API）                           |
|     Node · Publisher / Subscriber · Client / Server (RPC)         |
|     EventLoop (Notification + Deadline + Interval, 0 线程)        |
|     AsyncDispatcher (显式工作线程)                                 |
+-------------------------------------------------------------------+
| L2: 统一无锁通道层（RingChannel — 进程内 & 跨进程 100% 同代码）      |
|     Immutable Header (magic / version / type_hash / qos / layout) |
|     Dynamic Hot Header (独立缓存行: write_gen / epoch / bell)      |
|     Slots (内置 SampleHeader 信封 + Payload + SeqLock)             |
+-------------------------------------------------------------------+
| L1: 平台内存、唤醒与存活原语（极薄可替换层）                         |
|     PAL (必选):    Mutex / CondVar / Clock / Allocator / Yield    |
|     Region:       StaticRegion | HeapRegion | ShmRegion (可选)    |
|     Wake (IPC):   SHM Bell + Linux futex / macOS os_sync          |
|     Alive (IPC):  无 Daemon flock 存活探测与孤儿自愈                |
+-------------------------------------------------------------------+
| L0: 通用事件底座 umx_ev（独立零依赖，基于 PAL）                     |
+-------------------------------------------------------------------+
```

---

## 4. 从知名开源中间件吸收的核心优秀设计

综合源码级调研（`iceoryx2`、`keel`、`rmw_axon`、`eCAL`、`zenoh`、`zenoh-pico`、`rmw_zenoh`），以下设计纳入 UMX 1.0 架构蓝图：

### 4.1 SHM 数据面与无 Daemon 生命周期
- **具名文件 + `mmap(MAP_SHARED)` 替代 `shm_open`**（兼容 macOS 与 Linux）：
  - Linux 放 `/dev/shm/umx/<domain>/<topic>.shm`（`tmpfs` 零磁盘 IO）；macOS 放 `/tmp/umx/<domain>/<topic>.shm`。避开 macOS `shm_open` 31 字节名长限制、不支持子目录与不支持 `flock` 的硬伤。
- **`flock(LOCK_EX)` 无竞态初始化**（借鉴 `eCAL`）：双进程并发打开同一 Topic 时，持排他锁判断 `st_size` 并完成 Header 初始化后释放锁。
- **物理页预分配防 `SIGBUS`**（借鉴 `rmw_axon`）：Linux 用 `posix_fallocate`，macOS 用 `fcntl(F_PREALLOCATE)` + `ftruncate`，tmpfs 空间耗尽返回干净的 `UMX_ERR_NO_MEM` 而非致命崩溃。
- **无 Daemon 崩溃探测与自愈**（借鉴 `iceoryx2`）：存活端点持有共享锁 `flock(LOCK_SH)`，崩溃（含 `SIGKILL`）后内核瞬时释放；新打开者通过 `flock(LOCK_EX | LOCK_NB)` 探测是否全员离线，安全清理/重建陈旧 SHM；配合 `epoch` 避免读到上一代残留脏数据。

### 4.2 静态契约与动态热状态分离（借鉴 `iceoryx2` & `rmw_zenoh`）
- **`open_or_create` 强契约校验**：SHM Header 拆分为两个独立缓存行区域：
  - **Immutable Contract Header**：`magic`、`protocol_version`、`type_hash`（基于字段/大小/对齐）、`payload_size`、`queue_depth`、`overflow_policy`、`durability`。首创者定死，后续打开者严格校验一致，不匹配立刻返回 `UMX_ERR_TYPE_MISMATCH` / `UMX_ERR_QOS_MISMATCH`。
  - **Dynamic Hot Header**（独立缓存行防伪共享）：`write_gen`、`epoch`、`bell`、`last_publish_ns`、`active_pubs`、`active_subs`。

### 4.3 内置随路信封 `SampleHeader`（借鉴 `keel` & `iceoryx2`）
- 业务结构体不再强制写 `uint64_t timestamp;` 字段。每个槽位自动附带定长信封头（如 32B）：
  - `seq`（单调序列号，用于精确计算 `dropped_count` 与去重）
  - `published_ns`（框架自动填充的单调发布时刻）
  - `stamp_ns`（可选物理采样/仿真时刻，支持下游继承）
  - `source_id` / `flags`（发布者标识、追踪/RPC 标记）

### 4.4 消息可靠性、丢弃与背压策略（借鉴 `iceoryx2` / `keel` / `zenoh`）
- **Pub/Sub 高频流（默认）**：`OverflowPolicy::kOverwriteOldest` — 永不阻塞发布者，订阅端零开销精确累计 `dropped_count`。
- **Pub/Sub 关键事件**：`OverflowPolicy::kRejectNew` — 队列满时返回 `UMX_ERR_FULL`，绝不静默覆盖未消费关键指令；配合 `Durability::kTransientLocal` 支持晚加入订阅者拿到最新状态。
- **RPC 4 条铁律**（基于 `/@rpc/<name>/req` + `/@rpc/<name>/rep` 双内部通道）：
  1. 宁可 Fail-Fast 拒绝新请求（`UMX_ERR_BUSY`），绝不静默覆写排队中的旧请求；
  2. 每条请求携带 `req_id` + `deadline_ns`，服务端发现已过期直接丢弃不执行（防过载雪崩与陈旧控制指令误执行）；
  3. 响应严格按 `req_id` 匹配，客户端超时或取消后迟到响应静默丢弃；
  4. 底层保持 At-Most-Once 清晰语义，不对非幂等 RPC 做隐式自动重试。

### 4.5 跨进程唤醒与三合一事件循环（借鉴 `keel` & `iceoryx2`）
- **跨进程零 syscall 忙时唤醒**：SHM Bell 原子计数器 + Linux `futex(FUTEX_WAIT/WAKE)` / macOS 原生 `os_sync_wait_on_address`，再统一桥接到 `umx_ev`。
- **三合一 `EventLoop` / `WaitSet` 语义**（升级自现有 `umx_ev`）：
  - `OnData(sub, cb)`（Notification：数据到达触发）
  - `OnDataWithDeadline(sub, deadline_ns, cb, on_timeout)`（Deadline：数据到达或超时断流看门狗触发）
  - `AddPeriodic(period_ns, cb)`（Interval：绝对时间相位对齐周期定时器，防累计漂移与超时雪崩）

### 4.6 保留命名空间约定（借鉴 `zenoh`）
- 业务话题：`/sensor/imu`、`/cmd/vel`（规范化路径，禁止 `..` 与非法字符）；
- 内部保留前缀：`/@sys/...`（系统监控/拓扑）、`/@rpc/<service>/req` 与 `/@rpc/<service>/rep`（RPC 通道），与业务话题天然隔离。

### 4.7 留到 1.1+ 的进阶扩展（不阻塞 1.0，架构已留好口子）
- **大载荷零拷贝池（Zero-Copy RefCount Pool）**：小消息继续走 SeqLock 拷贝（无读锁、写端永不阻塞）；图像/点云等大消息通过引用计数 chunk 池 + `Sample<T>` RAII 借用实现端到端零拷贝；
- **轻量共享参数表（Blackboard）** 与 **SHM 滚动黑匣子（Flight Recorder）+ 272 桶延迟直方图**（借鉴 `keel`）；
- **原生 RTOS PAL 后端**（`pal_freertos.cc`、`UMX_SINGLE_THREADED` 无锁退化开关）。

---

## 5. 分步实施路线（每步先确认设计 → 最小实现 → macOS + Linux 双平台验收）

1. **Step 1 — 清理旧包袱 + 极简 PAL (`pal_posix`) + `umx_ev` 收口到 PAL**
2. **Step 2 — 内存段抽象 (`MemoryRegion`：`StaticRegion` / `HeapRegion` / `ShmRegion`)**（含 `flock` 防竞态 + `fallocate`/`F_PREALLOCATE` 防 `SIGBUS` + `fork()` 跨进程并发测试）
3. **Step 3 — 统一无锁通道 `RingChannel`**（Immutable/Dynamic Header 分离 + `SampleHeader` 信封 + `type_hash` 校验 + `OverwriteOldest`/`RejectNew` + `dropped_count` + 跨进程 `fork()` 读写压测）
4. **Step 4 — 跨进程唤醒（SHM Bell + `futex`/`os_sync`）+ `flock` 崩溃检测与自愈（真实 `SIGKILL` 测试）**
5. **Step 5 — L3 顶层 API（`Node` / `Publisher` / `Subscriber` / `LoanedSample` / 三合一 `EventLoop` / `AsyncDispatcher` + 纯 C API）**
6. **Step 6 — 基于双通道的轻量 RPC（`Client` / `Server`，含 `req_id` + `deadline_ns` + Fail-Fast + 进程内 & 跨进程双验证）**
