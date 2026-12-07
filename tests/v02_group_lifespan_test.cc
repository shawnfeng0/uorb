#include <gtest/gtest.h>

#include <umx/event_loop.h>
#include <umx/node.h>
#include <umx/topic.h>
#include <umx_pal/pal.h>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <map>
#include <string>
#include <thread>
#include <vector>

#if UMX_ENABLE_SHM
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>
#endif

namespace {

struct SensorMsg {
  static constexpr uint32_t kSchemaVersion = 1u;
  uint32_t seq;
  int32_t value;
};
UMX_ASSERT_WIRE_POD(SensorMsg, 8);

struct WrongTypeMsg {
  static constexpr uint32_t kSchemaVersion = 2u;
  uint32_t seq;
  int32_t value;
};
UMX_ASSERT_WIRE_POD(WrongTypeMsg, 8);

std::string MakeUniqueDomain(const char *tag) {
  static std::atomic<uint32_t> counter{1u};
  char buf[64];
  std::snprintf(buf, sizeof(buf), "v02_%s_%u", tag,
                counter.fetch_add(1u, std::memory_order_relaxed));
  return std::string(buf);
}

std::atomic<uint64_t> g_sim_ns{0u};
uint64_t ReadSimNs() { return g_sim_ns.load(std::memory_order_acquire); }

struct ScopedClockReset {
  ~ScopedClockReset() { umx::pal::SetClockHook(nullptr); }
};

// ============================================================================
// 1. Lifespan (Max-Age) Filtering across Typed, Bytes, Raw, and EventLoop
// ============================================================================

TEST(UmxV02Test, LifespanFiltersStaleInlineBytesAndRawSamples) {
  ScopedClockReset clock_guard;
  g_sim_ns.store(1000ULL * umx::pal::kNsPerMs, std::memory_order_release);
  umx::pal::SetClockHook(&ReadSimNs);

  const std::string dom = MakeUniqueDomain("life");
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
  bqos.queue_depth = 8u;
  bqos.arena_bytes = 2048u;
  bqos.durability = umx::Durability::kVolatile;

  auto ipub = node.Advertise<SensorMsg>("/life/sensor", iqos);
  auto isub = node.Subscribe<SensorMsg>("/life/sensor", iqos);
  auto rsub_inline = node.SubscribeRaw("/life/sensor");

  auto bpub = node.AdvertiseBytes("/life/blob", bqos);
  auto bsub = node.SubscribeBytes("/life/blob", bqos);
  auto rsub_zc = node.SubscribeRaw("/life/blob");
  ASSERT_TRUE(ipub && isub && rsub_inline && bpub && bsub && rsub_zc);

  constexpr uint64_t kMaxAgeNs = 50ULL * umx::pal::kNsPerMs;
  isub.SetMaxAgeNs(kMaxAgeNs);
  rsub_inline.SetMaxAgeNs(kMaxAgeNs);
  bsub.SetMaxAgeNs(kMaxAgeNs);
  rsub_zc.SetMaxAgeNs(kMaxAgeNs);
  EXPECT_EQ(isub.max_age_ns(), kMaxAgeNs);

  // Publish 2 samples at t = 1000 ms.
  ASSERT_EQ(ipub.Publish(SensorMsg{1u, 10}), UMX_OK);
  ASSERT_EQ(ipub.Publish(SensorMsg{2u, 20}), UMX_OK);
  ASSERT_EQ(bpub.Publish("old1", 4u), UMX_OK);
  ASSERT_EQ(bpub.Publish("old2", 4u), UMX_OK);

  // Advance clock past max_age (t = 1080 ms -> age 80 ms > 50 ms) and publish fresh sample #3.
  g_sim_ns.store(1080ULL * umx::pal::kNsPerMs, std::memory_order_release);
  ASSERT_EQ(ipub.Publish(SensorMsg{3u, 30}), UMX_OK);
  ASSERT_EQ(bpub.Publish("fresh", 5u), UMX_OK);

  // Typed Subscriber skips 2 stale samples and returns fresh #3.
  SensorMsg out{};
  ASSERT_EQ(isub.TryTake(&out), UMX_OK);
  EXPECT_EQ(out.seq, 3u);
  EXPECT_EQ(out.value, 30);
  EXPECT_EQ(isub.expired_count(), 2u);
  EXPECT_EQ(isub.TryTake(&out), UMX_ERR_EMPTY);

  // RawSubscriber (Inline) skips 2 stale samples and returns fresh #3.
  SensorMsg rout{};
  ASSERT_EQ(rsub_inline.TryTake(&rout, sizeof(rout)), UMX_OK);
  EXPECT_EQ(rout.seq, 3u);
  EXPECT_EQ(rsub_inline.expired_count(), 2u);

  // BytesSubscriber skips 2 stale views (releasing their arena leases!) and returns "fresh".
  umx::BytesView bv;
  ASSERT_EQ(bsub.TryTakeView(&bv), UMX_OK);
  EXPECT_EQ(bv.size(), 5u);
  EXPECT_EQ(::memcmp(bv.data(), "fresh", 5u), 0);
  EXPECT_EQ(bsub.expired_count(), 2u);
  bv.Release();

  // RawSubscriber (ZeroCopy) skips 2 stale frames and returns "fresh".
  char rbuf[16]{};
  umx::SampleMeta rmeta{};
  ASSERT_EQ(rsub_zc.TryTake(rbuf, sizeof(rbuf), &rmeta), UMX_OK);
  EXPECT_EQ(rmeta.payload_len, 5u);
  EXPECT_EQ(::memcmp(rbuf, "fresh", 5u), 0);
  EXPECT_EQ(rsub_zc.expired_count(), 2u);

  // Verify EventLoop::OnDataWithDeadline does NOT treat expired samples as fresh data!
  umx::EventLoop loop;
  int data_hits = 0;
  int timeout_hits = 0;
  ASSERT_TRUE(loop.OnDataWithDeadline(
      isub, 40ULL * umx::pal::kNsPerMs,
      [&](const SensorMsg & /*m*/) { ++data_hits; },
      [&]() { ++timeout_hits; }));

  // Publish at t = 1080 ms, then jump directly to t = 1150 ms (both expired > 50ms & watchdog > 40ms).
  ASSERT_EQ(ipub.Publish(SensorMsg{4u, 40}), UMX_OK);
  g_sim_ns.store(1150ULL * umx::pal::kNsPerMs, std::memory_order_release);
  EXPECT_EQ(loop.RunOnce(0), UMX_OK);
  EXPECT_EQ(data_hits, 0);
  EXPECT_EQ(timeout_hits, 1);
  EXPECT_EQ(isub.expired_count(), 3u);
}

// ============================================================================
// 2. EventLoop::OnGroupData Hot Discovery, Key Extraction & Type Filtering
// ============================================================================

TEST(UmxV02Test, EventLoopOnGroupDataHotDiscoveryAndFiltering) {
  ScopedClockReset clock_guard;
  g_sim_ns.store(2000ULL * umx::pal::kNsPerMs, std::memory_order_release);
  umx::pal::SetClockHook(&ReadSimNs);

  const std::string dom = MakeUniqueDomain("grp");
  umx::NodeOptions opts{};
  opts.domain = dom.c_str();
  umx::Node node(opts);
  ASSERT_TRUE(node);

  umx::TopicQos qos{};
  qos.scope = umx::Scope::kProcess;
  qos.queue_depth = 4u;
  qos.durability = umx::Durability::kTransientLocal;

  const umx::TopicGroup<SensorMsg> kSensors("/grp/imu", qos);

  // Member 0 exists BEFORE OnGroupData is registered.
  auto p0 = node.Advertise(kSensors[0]);
  // Decoy sibling sharing string prefix without path boundary + wrong type under same prefix.
  auto p_decoy = node.Advertise<SensorMsg>("/grp/imu_extra", qos);
  auto p_wrong = node.Advertise<WrongTypeMsg>("/grp/imu/wrong", qos);
  ASSERT_TRUE(p0 && p_decoy && p_wrong);

  ASSERT_EQ(p0.Publish(SensorMsg{1u, 100}), UMX_OK);
  ASSERT_EQ(p_decoy.Publish(SensorMsg{9u, 999}), UMX_OK);
  ASSERT_EQ(p_wrong.Publish(WrongTypeMsg{8u, 888}), UMX_OK);

  umx::EventLoop loop;
  std::map<std::string, int32_t> latest_by_key;
  int total_hits = 0;

  umx::GroupWatchOptions gopts{};
  gopts.policy = umx::ConsumePolicy::kSequential;
  gopts.poll_interval_ns = 25ULL * umx::pal::kNsPerMs;
  gopts.max_age_ns = 100ULL * umx::pal::kNsPerMs;

  auto gh = loop.OnGroupData(
      node, kSensors,
      [&](const char *key, const SensorMsg &m, const umx::SampleMeta &meta) {
        latest_by_key[key] = m.value;
        EXPECT_EQ(meta.payload_len, sizeof(SensorMsg));
        ++total_hits;
      },
      gopts);
  ASSERT_TRUE(gh.valid());

  // Initial member "0" was discovered immediately -> RunOnce(0) dispatches it now!
  EXPECT_EQ(loop.RunOnce(0), UMX_OK);
  EXPECT_EQ(total_hits, 1);
  EXPECT_EQ(latest_by_key["0"], 100);
  EXPECT_EQ(latest_by_key.count("wrong"), 0u);
  EXPECT_EQ(latest_by_key.count("imu_extra"), 0u);

  // Hot-plug members "1" and "aux" AFTER OnGroupData is already registered!
  auto p1 = node.Advertise(kSensors[1]);
  auto p_aux = node.Advertise(kSensors["aux"]);
  ASSERT_TRUE(p1 && p_aux);
  ASSERT_EQ(p1.Publish(SensorMsg{2u, 200}), UMX_OK);
  ASSERT_EQ(p_aux.Publish(SensorMsg{3u, 300}), UMX_OK);

  // Advance sim clock by 25 ms so the silent rescan timer triggers & dispatches immediately!
  g_sim_ns.store(2025ULL * umx::pal::kNsPerMs, std::memory_order_release);
  EXPECT_EQ(loop.RunOnce(0), UMX_OK);
  EXPECT_EQ(latest_by_key["1"], 200);
  EXPECT_EQ(latest_by_key["aux"], 300);
  EXPECT_EQ(total_hits, 3);

  // Verify subsequent normal publishes on newly discovered members fire without waiting for rescan.
  ASSERT_EQ(p_aux.Publish(SensorMsg{4u, 350}), UMX_OK);
  EXPECT_EQ(loop.RunOnce(0), UMX_OK);
  EXPECT_EQ(latest_by_key["aux"], 350);
  EXPECT_EQ(total_hits, 4);

  EXPECT_TRUE(loop.Remove(gh));
  // Further publishes must not invoke removed group callback.
  ASSERT_EQ(p0.Publish(SensorMsg{5u, 555}), UMX_OK);
  EXPECT_EQ(loop.RunOnce(0), UMX_ERR_TIMEOUT);
  EXPECT_EQ(total_hits, 4);
}

// ============================================================================
// 3. BytesTopicGroup & OnGroupRawData (Scope::kExportable Bridge Filter)
// ============================================================================

TEST(UmxV02Test, OnGroupBytesAndRawExportableFilter) {
  const std::string dom = MakeUniqueDomain("rawgrp");
  umx::NodeOptions opts{};
  opts.domain = dom.c_str();
  umx::Node node(opts);
  ASSERT_TRUE(node);

  // BytesTopicGroup
  umx::BytesTopicQos bqos{};
  bqos.scope = umx::Scope::kProcess;
  bqos.queue_depth = 4u;
  bqos.arena_bytes = 2048u;
  const umx::BytesTopicGroup kCams("/cam/rgb", bqos);

  auto cam0 = node.AdvertiseBytes(kCams[0]);
  ASSERT_TRUE(cam0);
  ASSERT_EQ(cam0.Publish("jpeg0", 5u), UMX_OK);

  umx::EventLoop loop;
  std::string got_key;
  std::string got_bytes;
  umx::GroupWatchOptions gopts{};
  gopts.poll_interval_ns = 0u;  // One-shot scan only
  auto h_bytes = loop.OnGroupData(
      node, kCams,
      [&](const char *key, const umx::BytesView &v) {
        got_key = key;
        got_bytes.assign(reinterpret_cast<const char *>(v.data()), v.size());
      },
      gopts);
  ASSERT_TRUE(h_bytes);
  EXPECT_EQ(loop.RunOnce(0), UMX_OK);
  EXPECT_EQ(got_key, "0");
  EXPECT_EQ(got_bytes, "jpeg0");

  // Raw group with exportable_only=true (requires SHM-backed or explicit Scope::kExportable).
#if UMX_ENABLE_SHM
  char dir_buf[128];
  std::snprintf(dir_buf, sizeof(dir_buf), "/tmp/umx_v02_exp_%u",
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
  } cleanup{dir_buf};

  umx::NodeOptions shopts{};
  shopts.domain = dom.c_str();
  shopts.shm_dir = dir_buf;
  umx::Node snode(shopts);
  ASSERT_TRUE(snode);

  umx::TopicQos mach_qos{};
  mach_qos.scope = umx::Scope::kMachine;
  mach_qos.queue_depth = 4u;
  umx::TopicQos exp_qos = mach_qos;
  exp_qos.scope = umx::Scope::kExportable;

  auto p_local = snode.Advertise<SensorMsg>("/exp/local_only", mach_qos);
  auto p_export = snode.Advertise<SensorMsg>("/exp/battery", exp_qos);
  ASSERT_TRUE(p_local && p_export);
  ASSERT_EQ(p_local.Publish(SensorMsg{1u, 11}), UMX_OK);
  ASSERT_EQ(p_export.Publish(SensorMsg{2u, 85}), UMX_OK);

  std::vector<std::string> exported_topics;
  int32_t exported_val = 0;
  auto h_raw = loop.OnGroupRawData(
      snode, "/exp",
      [&](const umx::TopicInfo &info, umx::RawSubscriber &rsub) {
        SensorMsg m{};
        if (rsub.TryTake(&m, sizeof(m)) == UMX_OK) {
          exported_topics.emplace_back(info.topic);
          exported_val = m.value;
        }
      },
      gopts, /*exportable_only=*/true);
  ASSERT_TRUE(h_raw);

  EXPECT_EQ(loop.RunOnce(0), UMX_OK);
  ASSERT_EQ(exported_topics.size(), 1u);
  EXPECT_EQ(exported_topics[0], "/exp/battery");
  EXPECT_EQ(exported_val, 85);
#endif
}

// ============================================================================
// 4. Re-Entrant Self-Remove & Concurrent AsyncDispatcher Remove (TSan/ASan!)
// ============================================================================

TEST(UmxV02Test, OnGroupDataReentrantAndExternalAsyncRemove) {
  const std::string dom = MakeUniqueDomain("rmgrp");
  umx::NodeOptions opts{};
  opts.domain = dom.c_str();
  umx::Node node(opts);
  ASSERT_TRUE(node);

  umx::TopicQos qos{};
  qos.scope = umx::Scope::kProcess;
  qos.queue_depth = 4u;
  const umx::TopicGroup<SensorMsg> kGrp("/rm/s", qos);

  auto p0 = node.Advertise(kGrp[0]);
  ASSERT_TRUE(p0);
  ASSERT_EQ(p0.Publish(SensorMsg{1u, 10}), UMX_OK);
  ASSERT_EQ(p0.Publish(SensorMsg{2u, 20}), UMX_OK);

  // 1) Re-entrant self-remove inside group callback
  {
    umx::EventLoop loop;
    umx::EventHandle gh{};
    int hits = 0;
    umx::GroupWatchOptions gopts{};
    gopts.poll_interval_ns = 10ULL * umx::pal::kNsPerMs;
    gh = loop.OnGroupData(
        node, kGrp,
        [&](const char * /*key*/, const SensorMsg & /*m*/) {
          ++hits;
          EXPECT_TRUE(loop.Remove(gh));
        },
        gopts);
    ASSERT_TRUE(gh);
    EXPECT_EQ(loop.RunOnce(0), UMX_OK);
    EXPECT_EQ(hits, 1);
  }

  // 2) Concurrent hot-discovery + external Remove() on running AsyncDispatcher
  {
    umx::AsyncDispatcher disp;
    ASSERT_EQ(disp.Start(), UMX_OK);

    std::atomic<int> hits{0};
    umx::GroupWatchOptions gopts{};
    gopts.poll_interval_ns = 10ULL * umx::pal::kNsPerMs;
    auto gh = disp.OnGroupData(
        node, kGrp,
        [&](const char * /*key*/, const SensorMsg & /*m*/) {
          hits.fetch_add(1, std::memory_order_release);
        },
        gopts);
    ASSERT_TRUE(gh);

    auto p1 = node.Advertise(kGrp[1]);
    ASSERT_TRUE(p1);
    ASSERT_EQ(p1.Publish(SensorMsg{3u, 30}), UMX_OK);

    const auto start = std::chrono::steady_clock::now();
    while (hits.load(std::memory_order_acquire) < 2 &&
           std::chrono::steady_clock::now() - start <
               std::chrono::milliseconds(500)) {
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    EXPECT_GE(hits.load(), 2);

    EXPECT_TRUE(disp.Remove(gh));
    disp.Stop();
  }
}

// ============================================================================
// 5. Cross-Process SHM Dynamic Group Discovery
// ============================================================================

#if UMX_ENABLE_SHM
TEST(UmxV02Test, CrossProcessShmOnGroupDataHotDiscovery) {
  char dir_buf[128];
  std::snprintf(dir_buf, sizeof(dir_buf), "/tmp/umx_v02_xgrp_%u",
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
  } cleanup{dir_buf};

  const std::string dom = MakeUniqueDomain("xgrp");
  umx::NodeOptions opts{};
  opts.domain = dom.c_str();
  opts.shm_dir = dir_buf;

  umx::TopicQos qos{};
  qos.scope = umx::Scope::kMachine;
  qos.queue_depth = 4u;
  qos.durability = umx::Durability::kTransientLocal;
  const umx::TopicGroup<SensorMsg> kImu("/xgrp/imu", qos);

  umx::Node parent(opts);
  ASSERT_TRUE(parent);

  umx::EventLoop loop;
  std::map<std::string, int32_t> got;
  umx::GroupWatchOptions gopts{};
  gopts.poll_interval_ns = 15ULL * umx::pal::kNsPerMs;
  auto gh = loop.OnGroupData(
      parent, kImu,
      [&](const char *key, const SensorMsg &m) { got[key] = m.value; }, gopts);
  ASSERT_TRUE(gh);

  int done_pipe[2] = {-1, -1};
  ASSERT_EQ(::pipe(done_pipe), 0);

  const pid_t pid = ::fork();
  ASSERT_GE(pid, 0);
  if (pid == 0) {
    ::close(done_pipe[1]);
    umx::Node child(opts);
    if (!child) _exit(1);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    auto p0 = child.Advertise(kImu[0]);
    auto p1 = child.Advertise(kImu[1]);
    if (!p0 || !p1) _exit(2);
    if (p0.Publish(SensorMsg{1u, 111}) != UMX_OK) _exit(3);
    if (p1.Publish(SensorMsg{2u, 222}) != UMX_OK) _exit(4);
    char ch = 0;
    const ssize_t n = ::read(done_pipe[0], &ch, 1);
    (void)n;
    ::close(done_pipe[0]);
    _exit(0);
  }
  ::close(done_pipe[0]);

  const auto start = std::chrono::steady_clock::now();
  while ((got.count("0") == 0u || got.count("1") == 0u) &&
         std::chrono::steady_clock::now() - start < std::chrono::seconds(2)) {
    (void)loop.RunOnce(200LL * static_cast<int64_t>(umx::pal::kNsPerMs));
  }
  const char wake = 'x';
  const ssize_t wn = ::write(done_pipe[1], &wake, 1);
  (void)wn;
  ::close(done_pipe[1]);

  int status = 0;
  ASSERT_EQ(::waitpid(pid, &status, 0), pid);
  ASSERT_TRUE(WIFEXITED(status));
  EXPECT_EQ(WEXITSTATUS(status), 0);

  EXPECT_EQ(got["0"], 111);
  EXPECT_EQ(got["1"], 222);
}
#endif

}  // namespace
