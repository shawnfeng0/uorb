#include <gtest/gtest.h>

#include <umx/easy.h>
#include <umx/event_loop.h>
#include <umx/node.h>
#include <umx/topic.h>
#include <umx_pal/pal.h>

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

#if UMX_ENABLE_SHM
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>
#endif

namespace {

struct ImuMsg {
  uint32_t seq;
  float ax;
  float ay;
  float az;
};
UMX_ASSERT_WIRE_POD(ImuMsg, 16);

struct CmdMsg {
  uint32_t cmd_id;
  int32_t target;
};
UMX_ASSERT_WIRE_POD(CmdMsg, 8);

std::string MakeUniqueDomain(const char *tag) {
  static std::atomic<uint32_t> counter{1u};
  char buf[64];
  std::snprintf(buf, sizeof(buf), "el_%s_%u", tag,
                counter.fetch_add(1u, std::memory_order_relaxed));
  return std::string(buf);
}

std::atomic<uint64_t> g_sim_clock_ns{0u};
uint64_t ReadSimClock() {
  return g_sim_clock_ns.load(std::memory_order_acquire);
}

struct ScopedClockReset {
  ~ScopedClockReset() { umx::pal::SetClockHook(nullptr); }
};

struct ScopedEasyCleanup {
  ~ScopedEasyCleanup() { umx::easy::Shutdown(); }
};

// ============================================================================
// 1. EventLoop OnData across Typed, Bytes, and Raw subscribers + Multi-Channel Wake
// ============================================================================

TEST(UmxEventLoopTest, OnDataTypedBytesRawAndMultiChannelWakeup) {
  const std::string dom = MakeUniqueDomain("ondata");
  umx::NodeOptions opts{};
  opts.domain = dom.c_str();
  umx::Node node(opts);
  ASSERT_TRUE(node);

  umx::TopicQos iqos{};
  iqos.scope = umx::Scope::kProcess;
  iqos.queue_depth = 8u;
  iqos.durability = umx::Durability::kVolatile;

  umx::BytesTopicQos bqos{};
  bqos.scope = umx::Scope::kProcess;
  bqos.queue_depth = 4u;
  bqos.arena_bytes = 2048u;
  bqos.durability = umx::Durability::kVolatile;

  auto imu_pub = node.Advertise<ImuMsg>("/el/imu", iqos);
  auto imu_sub = node.Subscribe<ImuMsg>("/el/imu", iqos);

  auto cmd_pub = node.Advertise<CmdMsg>("/el/cmd", iqos);
  auto cmd_sub = node.Subscribe<CmdMsg>("/el/cmd", iqos);

  auto blob_pub = node.AdvertiseBytes("/el/blob", bqos);
  auto blob_sub = node.SubscribeBytes("/el/blob", bqos);

  auto raw_sub = node.SubscribeRaw("/el/cmd");
  ASSERT_TRUE(imu_pub && imu_sub && cmd_pub && cmd_sub && blob_pub &&
              blob_sub && raw_sub);

  umx::EventLoop loop;
  std::atomic<uint32_t> imu_sum{0u};
  std::atomic<uint32_t> cmd_count{0u};
  std::atomic<uint32_t> raw_count{0u};
  std::string last_blob;

  // 2-arg callback (msg, meta)
  auto h1 = loop.OnData(imu_sub, [&](const ImuMsg &m, const umx::SampleMeta &meta) {
    imu_sum.fetch_add(m.seq, std::memory_order_relaxed);
    EXPECT_EQ(meta.payload_len, sizeof(ImuMsg));
  });
  // 1-arg convenience callback (msg)
  auto h2 = loop.OnData(cmd_sub, [&](const CmdMsg &c) {
    EXPECT_EQ(c.target, -7);
    cmd_count.fetch_add(1u, std::memory_order_relaxed);
  });
  // BytesSubscriber zero-copy view callback
  auto h3 = loop.OnData(blob_sub, [&](const umx::BytesView &v) {
    last_blob.assign(reinterpret_cast<const char *>(v.data()), v.size());
  });
  // RawSubscriber callback
  auto h4 = loop.OnData(raw_sub, [&](umx::RawSubscriber &rs) {
    CmdMsg raw_c{};
    if (rs.TryTake(&raw_c, sizeof(raw_c)) == UMX_OK) {
      raw_count.fetch_add(1u, std::memory_order_relaxed);
    }
  });
  ASSERT_TRUE(h1 && h2 && h3 && h4);

  // Non-blocking poll when idle returns UMX_ERR_TIMEOUT.
  size_t dispatched = 99u;
  EXPECT_EQ(loop.RunOnce(0, &dispatched), UMX_ERR_TIMEOUT);
  EXPECT_EQ(dispatched, 0u);

  // Publish from background thread while main thread blocks inside RunOnce().
  std::thread prod([&]() {
    std::this_thread::sleep_for(std::chrono::milliseconds(8));
    ASSERT_EQ(imu_pub.Publish(ImuMsg{10u, 1, 2, 3}), UMX_OK);
    ASSERT_EQ(imu_pub.Publish(ImuMsg{20u, 4, 5, 6}), UMX_OK);
    ASSERT_EQ(cmd_pub.Publish(CmdMsg{1u, -7}), UMX_OK);
    const char payload[] = "frame_ok";
    ASSERT_EQ(blob_pub.Publish(payload, sizeof(payload) - 1u), UMX_OK);
  });

  // Drain all 5 dispatched callbacks (2 imu + 1 cmd + 1 raw + 1 blob) across RunOnce calls.
  size_t total_dispatched = 0u;
  const auto start = std::chrono::steady_clock::now();
  while (total_dispatched < 5u &&
         std::chrono::steady_clock::now() - start <
             std::chrono::milliseconds(500)) {
    size_t n = 0u;
    const umx_err rc =
        loop.RunOnce(200LL * static_cast<int64_t>(umx::pal::kNsPerMs), &n);
    if (rc == UMX_OK) {
      total_dispatched += n;
    }
  }
  prod.join();

  EXPECT_EQ(imu_sum.load(), 30u);
  EXPECT_EQ(cmd_count.load(), 1u);
  EXPECT_EQ(raw_count.load(), 1u);
  EXPECT_EQ(last_blob, "frame_ok");
}

// ============================================================================
// 2. Deterministic OnDataWithDeadline + Phase-Aligned AddPeriodic (Sim Clock)
// ============================================================================

TEST(UmxEventLoopTest, DeadlineWatchdogAndPhaseAlignedPeriodicWithSimClock) {
  ScopedClockReset clock_guard;
  g_sim_clock_ns.store(1000ULL * umx::pal::kNsPerMs, std::memory_order_release);
  umx::pal::SetClockHook(&ReadSimClock);

  const std::string dom = MakeUniqueDomain("sim");
  umx::NodeOptions opts{};
  opts.domain = dom.c_str();
  umx::Node node(opts);
  ASSERT_TRUE(node);

  umx::TopicQos qos{};
  qos.scope = umx::Scope::kProcess;
  qos.durability = umx::Durability::kVolatile;
  auto pub = node.Advertise<ImuMsg>("/sim/imu", qos);
  auto sub = node.Subscribe<ImuMsg>("/sim/imu", qos);
  ASSERT_TRUE(pub && sub);

  umx::EventLoop loop;
  int data_hits = 0;
  int watchdog_hits = 0;
  int periodic_hits = 0;

  // Watchdog deadline = 50 ms; periodic = 20 ms.
  auto hw = loop.OnDataWithDeadline(
      sub, 50ULL * umx::pal::kNsPerMs,
      [&](const ImuMsg & /*m*/) { ++data_hits; },
      [&]() { ++watchdog_hits; });
  auto hp = loop.AddPeriodic(20ULL * umx::pal::kNsPerMs,
                             [&]() { ++periodic_hits; });
  ASSERT_TRUE(hw && hp);

  // Advance to +20 ms: periodic fires (1), watchdog does NOT fire yet.
  g_sim_clock_ns.store(1020ULL * umx::pal::kNsPerMs, std::memory_order_release);
  EXPECT_EQ(loop.RunOnce(0), UMX_OK);
  EXPECT_EQ(periodic_hits, 1);
  EXPECT_EQ(watchdog_hits, 0);

  // Advance to +40 ms and publish data: both data & periodic fire; watchdog resets to 1040+50=1090 ms!
  g_sim_clock_ns.store(1040ULL * umx::pal::kNsPerMs, std::memory_order_release);
  ASSERT_EQ(pub.Publish(ImuMsg{1u, 0, 0, 0}), UMX_OK);
  EXPECT_EQ(loop.RunOnce(0), UMX_OK);
  EXPECT_EQ(data_hits, 1);
  EXPECT_EQ(periodic_hits, 2);
  EXPECT_EQ(watchdog_hits, 0);

  // Advance to +65 ms (past original 1050 ms deadline, but before reset 1090 ms deadline):
  // periodic fires (3, phase-aligned to 1060 -> next 1080), watchdog still 0!
  g_sim_clock_ns.store(1065ULL * umx::pal::kNsPerMs, std::memory_order_release);
  EXPECT_EQ(loop.RunOnce(0), UMX_OK);
  EXPECT_EQ(periodic_hits, 3);
  EXPECT_EQ(watchdog_hits, 0);

  // Advance to +95 ms (past 1080 ms periodic & 1090 ms watchdog): both fire!
  g_sim_clock_ns.store(1095ULL * umx::pal::kNsPerMs, std::memory_order_release);
  EXPECT_EQ(loop.RunOnce(0), UMX_OK);
  EXPECT_EQ(periodic_hits, 4);
  EXPECT_EQ(watchdog_hits, 1);
}

// ============================================================================
// 3. Instant Stop() Wakeup, Re-Entrant Remove(), and Real Periodic Timer
// ============================================================================

TEST(UmxEventLoopTest, StopWakesBlockedRunAndReentrantRemoveIsSafe) {
  const std::string dom = MakeUniqueDomain("stop");
  umx::NodeOptions opts{};
  opts.domain = dom.c_str();
  umx::Node node(opts);
  ASSERT_TRUE(node);

  umx::TopicQos qos{};
  qos.scope = umx::Scope::kProcess;
  qos.durability = umx::Durability::kVolatile;
  auto pub = node.Advertise<CmdMsg>("/stop/cmd", qos);
  auto sub = node.Subscribe<CmdMsg>("/stop/cmd", qos);
  ASSERT_TRUE(pub && sub);

  umx::EventLoop loop;
  umx::EventHandle self_handle{};
  int cb_count = 0;

  // Callback removes ITSELF re-entrantly on first message!
  self_handle = loop.OnData(sub, [&](const CmdMsg & /*c*/) {
    ++cb_count;
    EXPECT_TRUE(loop.Remove(self_handle));
  });
  ASSERT_TRUE(self_handle);

  ASSERT_EQ(pub.Publish(CmdMsg{1u, 1}), UMX_OK);
  ASSERT_EQ(pub.Publish(CmdMsg{2u, 2}), UMX_OK);
  EXPECT_EQ(loop.RunOnce(0), UMX_OK);
  // Must have fired exactly once because it removed itself on message 1!
  EXPECT_EQ(cb_count, 1);

  // Now block indefinitely inside Run() and verify Stop() from another thread
  // unblocks in well under 100 ms.
  std::atomic<bool> entered{false};
  std::thread runner([&]() {
    entered.store(true, std::memory_order_release);
    EXPECT_EQ(loop.Run(), UMX_OK);
  });

  while (!entered.load(std::memory_order_acquire)) {
    std::this_thread::yield();
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(10));

  const auto t0 = std::chrono::steady_clock::now();
  loop.Stop();
  runner.join();
  const auto dt_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                         std::chrono::steady_clock::now() - t0)
                         .count();
  EXPECT_LT(dt_ms, 100);
}

// ============================================================================
// 4. AsyncDispatcher Explicit Start/Stop & Synchronous Lifetime-Safe Remove()
// ============================================================================

TEST(UmxEventLoopTest, AsyncDispatcherRemoveWaitsForInFlightCallback) {
  const std::string dom = MakeUniqueDomain("async");
  umx::NodeOptions opts{};
  opts.domain = dom.c_str();
  umx::Node node(opts);
  ASSERT_TRUE(node);

  umx::TopicQos qos{};
  qos.scope = umx::Scope::kProcess;
  qos.durability = umx::Durability::kVolatile;
  auto pub = node.Advertise<CmdMsg>("/async/cmd", qos);
  auto sub = node.Subscribe<CmdMsg>("/async/cmd", qos);
  ASSERT_TRUE(pub && sub);

  umx::AsyncDispatcher disp;
  ASSERT_FALSE(disp.running());
  ASSERT_EQ(disp.Start(), UMX_OK);
  ASSERT_TRUE(disp.running());
  // Double Start returns UMX_ERR_BUSY.
  EXPECT_EQ(disp.Start(), UMX_ERR_BUSY);

  std::atomic<bool> in_cb{false};
  std::atomic<bool> cb_finished{false};

  {
    // Local stack variable captured by callback — Remove() MUST wait until
    // the in-flight callback finishes before this scope destroys `local_val`!
    int local_val = 0;
    auto h = disp.OnData(sub, [&](const CmdMsg &c) {
      in_cb.store(true, std::memory_order_release);
      std::this_thread::sleep_for(std::chrono::milliseconds(25));
      local_val += static_cast<int>(c.cmd_id);
      cb_finished.store(true, std::memory_order_release);
    });
    ASSERT_TRUE(h);

    ASSERT_EQ(pub.Publish(CmdMsg{99u, 0}), UMX_OK);
    while (!in_cb.load(std::memory_order_acquire)) {
      std::this_thread::yield();
    }

    // Remove while callback is sleeping inside the dispatcher thread.
    EXPECT_TRUE(disp.Remove(h));
    // By the time Remove() returns, callback MUST have completed!
    EXPECT_TRUE(cb_finished.load(std::memory_order_acquire));
    EXPECT_EQ(local_val, 99);
  }

  disp.Stop();
  EXPECT_FALSE(disp.running());
}

// ============================================================================
// 5. L3+ Lazy One-Line easy.h (Publish / Read / WaitRead / Subscribe + Guard)
// ============================================================================

TEST(UmxEventLoopTest, EasyFacadeOneLinePublishReadAndSubscriptionGuard) {
  ScopedEasyCleanup cleanup;
  umx::easy::Shutdown();

  const std::string dom = MakeUniqueDomain("easy");
  umx::NodeOptions nopts{};
  nopts.domain = dom.c_str();
  nopts.source_id = 55u;
  ASSERT_EQ(umx::easy::Configure(nopts), UMX_OK);

  umx::TopicQos qos{};
  qos.scope = umx::Scope::kProcess;
  qos.queue_depth = 4u;
  const umx::Topic<ImuMsg> kImu("/easy/imu", qos);

  // 1. One-line Publish & Read (zero background threads started yet!)
  ASSERT_EQ(umx::Publish(kImu, ImuMsg{101u, 1.0f, 2.0f, 3.0f}, 8888u), UMX_OK);

  ImuMsg out{};
  umx::SampleMeta meta{};
  ASSERT_EQ(umx::Read(kImu, &out, &meta), UMX_OK);
  EXPECT_EQ(out.seq, 101u);
  EXPECT_EQ(meta.stamp_ns, 8888u);
  EXPECT_EQ(meta.source_id, 55u);
  // No new sample yet -> UMX_ERR_EMPTY.
  EXPECT_EQ(umx::Read(kImu, &out), UMX_ERR_EMPTY);

  // Publish again -> Read returns latest.
  ASSERT_EQ(umx::Publish(kImu, ImuMsg{102u, 4.0f, 5.0f, 6.0f}), UMX_OK);
  ASSERT_EQ(umx::Read(kImu, &out), UMX_OK);
  EXPECT_EQ(out.seq, 102u);

  // 2. One-line Subscribe returning RAII SubscriptionGuard (lazily starts AsyncDispatcher)
  std::atomic<uint32_t> received_sum{0u};
  std::atomic<uint32_t> received_cnt{0u};
  {
    auto guard = umx::Subscribe(kImu, [&](const ImuMsg &m) {
      received_sum.fetch_add(m.seq, std::memory_order_relaxed);
      received_cnt.fetch_add(1u, std::memory_order_release);
    });
    ASSERT_TRUE(guard.valid());

    // Wait for initial TransientLocal sample (seq=102) + 2 newly published samples!
    ASSERT_EQ(umx::Publish(kImu, ImuMsg{200u, 0, 0, 0}), UMX_OK);
    ASSERT_EQ(umx::Publish(kImu, ImuMsg{300u, 0, 0, 0}), UMX_OK);

    const auto start = std::chrono::steady_clock::now();
    while (received_cnt.load(std::memory_order_acquire) < 3u &&
           std::chrono::steady_clock::now() - start <
               std::chrono::milliseconds(500)) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    EXPECT_EQ(received_cnt.load(), 3u);
    EXPECT_EQ(received_sum.load(), 102u + 200u + 300u);
  }
  // After guard leaves scope, publishing must NOT invoke the destroyed lambda!
  ASSERT_EQ(umx::Publish(kImu, ImuMsg{999u, 0, 0, 0}), UMX_OK);
  std::this_thread::sleep_for(std::chrono::milliseconds(10));
  EXPECT_EQ(received_cnt.load(), 3u);

  // 3. WaitRead blocking helper
  ASSERT_EQ(umx::WaitRead(kImu, &out,
                          200LL * static_cast<int64_t>(umx::pal::kNsPerMs)),
            UMX_OK);
  EXPECT_EQ(out.seq, 999u);
}

// ============================================================================
// 6. Cross-Process EventLoop Multi-Channel SHM Wakeup (futex_waitv on Linux)
// ============================================================================

#if UMX_ENABLE_SHM
TEST(UmxEventLoopTest, CrossProcessShmMultiChannelEventLoop) {
  char dir_buf[128];
  std::snprintf(dir_buf, sizeof(dir_buf), "/tmp/umx_el_shm_%u",
                static_cast<unsigned>(::getpid()));
  ::mkdir(dir_buf, 0700);

  struct DirCleanup {
    std::string p;
    ~DirCleanup() {
      char cmd[256];
      std::snprintf(cmd, sizeof(cmd), "rm -rf '%s'", p.c_str());
      const int rc = std::system(cmd);
      (void)rc;
    }
  } dir_cleanup{dir_buf};

  const std::string dom = MakeUniqueDomain("xshm");
  umx::NodeOptions opts{};
  opts.domain = dom.c_str();
  opts.shm_dir = dir_buf;

  umx::TopicQos qos{};
  qos.scope = umx::Scope::kMachine;
  qos.queue_depth = 8u;
  qos.durability = umx::Durability::kVolatile;
  const umx::Topic<CmdMsg> kChA("/xloop/a", qos);
  const umx::Topic<CmdMsg> kChB("/xloop/b", qos);

  umx::Node parent(opts);
  ASSERT_TRUE(parent);
  auto sub_a = parent.Subscribe(kChA);
  auto sub_b = parent.Subscribe(kChB);
  ASSERT_TRUE(sub_a && sub_b);

  umx::EventLoop loop;
  uint32_t sum_a = 0u;
  uint32_t sum_b = 0u;
  ASSERT_TRUE(loop.OnData(sub_a, [&](const CmdMsg &c) { sum_a += c.cmd_id; }));
  ASSERT_TRUE(loop.OnData(sub_b, [&](const CmdMsg &c) { sum_b += c.cmd_id; }));

  const pid_t pid = ::fork();
  ASSERT_GE(pid, 0);
  if (pid == 0) {
    umx::Node child(opts);
    auto pa = child.Advertise(kChA);
    auto pb = child.Advertise(kChB);
    if (!pa || !pb) _exit(1);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    if (pa.Publish(CmdMsg{11u, 0}) != UMX_OK) _exit(2);
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    if (pb.Publish(CmdMsg{22u, 0}) != UMX_OK) _exit(3);
    _exit(0);
  }

  const auto t0 = std::chrono::steady_clock::now();
  while ((sum_a < 11u || sum_b < 22u) &&
         std::chrono::steady_clock::now() - t0 < std::chrono::seconds(2)) {
    (void)loop.RunOnce(500LL * static_cast<int64_t>(umx::pal::kNsPerMs));
  }

  int status = 0;
  ASSERT_EQ(::waitpid(pid, &status, 0), pid);
  ASSERT_TRUE(WIFEXITED(status));
  EXPECT_EQ(WEXITSTATUS(status), 0);
  EXPECT_EQ(sum_a, 11u);
  EXPECT_EQ(sum_b, 22u);
}
#endif

}  // namespace
