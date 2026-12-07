#include <gtest/gtest.h>

#include <array>
#include <atomic>
#include <cstdint>
#include <cstring>
#include <functional>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <thread>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <vector>

#if __cplusplus >= 201703L
#include <optional>
#endif

#if UMX_ENABLE_SHM
#include <sys/wait.h>
#include <unistd.h>
#endif

#include <umx/codec_flatbuffers.h>
#include <umx/codec_stl.h>
#include <umx/local_channel.h>
#include <umx/node.h>
#include <umx/topic.h>
#include <umx/type_traits.h>

namespace {

// ============================================================================
// 1. Compile-Time Type Safety Matrix (ZERO Macros!)
// ============================================================================

enum class SensorKind : uint8_t { kImu = 1, kLidar = 2, kCam = 3 };

struct PlainWirePod {
  uint32_t id;
  float ax;
  float ay;
  float az;
  int16_t raw[4];
};
UMX_ASSERT_WIRE_POD(PlainWirePod, 24);

struct PodWithStdArray {
  uint32_t seq;
  std::array<float, 3> vec;
};

struct PodWithRawFnPtr {
  uint32_t id;
  void (*callback)(int);
};

struct PodWithRawPtr {
  uint32_t id;
  int *ptr;
};

struct NestedHiddenPtr {
  uint32_t tag;
  PodWithRawFnPtr inner;
};

struct PodWithFnPtrArray {
  uint32_t id;
  void (*handlers[2])();
};

struct NonSerializableObj {
  std::string name;
  std::function<int(int)> fn;
};

struct WithSharedPtr {
  uint32_t id;
  std::shared_ptr<int> handle;
};

struct WithUniquePtr {
  uint32_t id;
  std::unique_ptr<int> owned;
};

class EncapsulatedPrivateClass {
 public:
  explicit EncapsulatedPrivateClass(int v) : secret_(v) {}
  int value() const { return secret_; }

 private:
  int secret_;
};

class EncapsulatedStringClass {
 public:
  explicit EncapsulatedStringClass(std::string s) : secret_(std::move(s)) {}
  const std::string &value() const { return secret_; }

 private:
  std::string secret_;
};

// Complex nested C++17 aggregate with STL containers — ZERO user macros!
struct Waypoint {
  double x;
  double y;
  float yaw;
  SensorKind kind;
};

struct MissionPlan {
  uint32_t mission_id;
  bool active;
  std::string name;
  std::vector<Waypoint> waypoints;
  std::vector<uint8_t> raw_blob;
  std::array<int32_t, 3> home_xyz;
  int16_t flags_arr[2];
  std::pair<std::string, uint64_t> owner;
  std::tuple<uint8_t, int32_t, std::string> meta_tuple;
  std::map<std::string, int32_t> params;
  std::unordered_map<uint32_t, std::string> labels;
  std::set<int32_t> allowed_zones;
#if __cplusplus >= 201703L
  std::optional<std::string> note;
  std::optional<double> timeout_s;
#endif
};

// Structural TypeHash sensitivity check structs
struct SchemaV1 {
  int32_t a;
  std::string b;
};
struct SchemaV2Swap {
  std::string b;
  int32_t a;
};
struct SchemaV3Wider {
  int64_t a;
  std::string b;
};

// Compile-time assertions proving 4-tier classification!
static_assert(umx::IsWireSafePod<PlainWirePod>::value,
              "Plain POD must be wire-safe");
static_assert(umx::IsWireSafePod<PodWithStdArray>::value,
              "POD with std::array<float,3> must be wire-safe");
static_assert(!umx::IsWireSafePod<void (*)()>::value,
              "Raw function pointer must not be wire-safe");
static_assert(!umx::IsWireSafePod<int *>::value,
              "Raw pointer must not be wire-safe");
static_assert(!umx::IsSerializable<NonSerializableObj>::value,
              "Struct with std::function must not be serializable");
static_assert(!umx::IsSerializable<WithSharedPtr>::value,
              "Struct with std::shared_ptr must not be serializable");
static_assert(!umx::IsSerializable<WithUniquePtr>::value,
              "Struct with std::unique_ptr must not be serializable");
static_assert(!umx::IsSerializable<EncapsulatedStringClass>::value,
              "Private encapsulated non-POD class without Codec must not be serializable");
static_assert(!umx::IsSerializable<std::vector<void (*)()>>::value,
              "std::vector of function pointers must not be serializable");
static_assert(!umx::IsSerializable<std::vector<std::function<void()>>>::value,
              "std::vector of std::function must not be serializable");
static_assert(umx::IsSerializable<std::string>::value,
              "std::string must be serializable");
static_assert(umx::IsSerializable<std::vector<int32_t>>::value,
              "std::vector<int32_t> must be serializable");

#if __cplusplus >= 201703L
static_assert(!umx::IsSerializable<EncapsulatedPrivateClass>::value,
              "Private encapsulated class without Codec must not be serializable on C++17");
// C++17 deep recursive member scanning catches hidden raw pointers & fn pointers
// EVEN inside trivially_copyable POD structs!
static_assert(std::is_trivially_copyable<PodWithRawFnPtr>::value,
              "Sanity check: C++ considers fn-ptr struct trivially copyable");
static_assert(!umx::IsWireSafePod<PodWithRawFnPtr>::value,
              "C++17 deep scan must reject hidden raw function pointer in POD!");
static_assert(!umx::IsSerializable<PodWithRawFnPtr>::value,
              "C++17 deep scan must reject PodWithRawFnPtr from serialization!");
static_assert(!umx::IsWireSafePod<PodWithRawPtr>::value,
              "C++17 deep scan must reject hidden raw pointer in POD!");
static_assert(!umx::IsWireSafePod<NestedHiddenPtr>::value,
              "C++17 deep scan must reject deeply nested function pointer!");
static_assert(!umx::IsWireSafePod<PodWithFnPtrArray>::value,
              "C++17 deep scan must reject function pointer array!");
static_assert(umx::IsSerializable<Waypoint>::value,
              "Zero-macro aggregate Waypoint must be serializable");
static_assert(umx::IsSerializable<MissionPlan>::value,
              "Zero-macro complex STL aggregate MissionPlan must be serializable");
static_assert(umx::Codec<SchemaV1>::kTypeHash !=
                  umx::Codec<SchemaV2Swap>::kTypeHash,
              "Swapped field order must produce distinct structural TypeHash");
static_assert(umx::Codec<SchemaV1>::kTypeHash !=
                  umx::Codec<SchemaV3Wider>::kTypeHash,
              "Changed field width must produce distinct structural TypeHash");
#endif

std::string UniqueSerDomain(const char *tag) {
  static std::atomic<uint32_t> counter{1};
  return std::string("umx_ser_") + tag + "_" +
         std::to_string(counter.fetch_add(1u));
}

// ============================================================================
// 2. Tier 2 Zero-Macro STL + Aggregate Serialization Tests
// ============================================================================

TEST(UmxSerializationTest, DirectStlContainersZeroMacroRoundTrip) {
  umx::NodeOptions nopts{};
  const std::string dom = UniqueSerDomain("stl_direct");
  nopts.domain = dom.c_str();
  umx::Node node(nopts);
  ASSERT_TRUE(node.valid());

  umx::BytesTopicQos qos = umx::EncodedTopic<std::string>::DefaultQos();
  qos.scope = umx::Scope::kProcess;
  auto pub_str = umx::AdvertiseEncoded<std::string>(node, "/stl/str", qos);
  auto sub_str = umx::SubscribeEncoded<std::string>(node, "/stl/str", qos);
  ASSERT_TRUE(pub_str.valid() && sub_str.valid());

  ASSERT_EQ(pub_str.Publish("hello zero-macro UMX!"), UMX_OK);
  std::string got_s;
  ASSERT_EQ(sub_str.TryTake(&got_s), UMX_OK);
  EXPECT_EQ(got_s, "hello zero-macro UMX!");

  // std::vector<std::string>
  auto pub_vec =
      umx::AdvertiseEncoded<std::vector<std::string>>(node, "/stl/vec", qos);
  auto sub_vec =
      umx::SubscribeEncoded<std::vector<std::string>>(node, "/stl/vec", qos);
  ASSERT_TRUE(pub_vec.valid() && sub_vec.valid());

  std::vector<std::string> in_vec{"alpha", "", "gamma-123"};
  ASSERT_EQ(pub_vec.Publish(in_vec), UMX_OK);
  std::vector<std::string> out_vec;
  ASSERT_EQ(sub_vec.TryTake(&out_vec), UMX_OK);
  EXPECT_EQ(out_vec, in_vec);
}

#if __cplusplus >= 201703L
TEST(UmxSerializationTest, Cxx17ZeroMacroNestedAggregateRoundTripAndCorruption) {
  umx::NodeOptions nopts{};
  const std::string dom = UniqueSerDomain("agg_nested");
  nopts.domain = dom.c_str();
  umx::Node node(nopts);
  ASSERT_TRUE(node.valid());

  auto qos = umx::EncodedTopic<MissionPlan>::DefaultQos();
  qos.scope = umx::Scope::kProcess;
  qos.arena_bytes = 16384u;
  const umx::EncodedTopic<MissionPlan> kMission("/nav/mission", qos);

  auto pub = umx::AdvertiseEncoded(node, kMission);
  auto sub = umx::SubscribeEncoded(node, kMission);
  ASSERT_TRUE(pub.valid() && sub.valid());

  MissionPlan in{};
  in.mission_id = 42u;
  in.active = true;
  in.name = "patrol_sector_7";
  in.waypoints = {{1.25, -3.5, 0.75f, SensorKind::kLidar},
                  {10.0, 20.5, -1.5f, SensorKind::kCam}};
  in.raw_blob = {0x00u, 0x11u, 0xFFu, 0xABu};
  in.home_xyz = {100, -200, 300};
  in.flags_arr[0] = -7;
  in.flags_arr[1] = 1024;
  in.owner = {"planner_v2", 9876543210ULL};
  in.meta_tuple = std::make_tuple(static_cast<uint8_t>(9u), -42,
                                  std::string("auto"));
  in.params["speed"] = 5;
  in.params["altitude"] = 120;
  in.labels[1u] = "start";
  in.labels[2u] = "goal";
  in.allowed_zones = {1, 3, 7};
  in.note = std::string("zero-macro optional present");
  in.timeout_s = std::nullopt;

  ASSERT_EQ(pub.Publish(in, 5555ULL, UMX_FLAG_KEYFRAME), UMX_OK);

  MissionPlan out{};
  umx::SampleMeta meta{};
  ASSERT_EQ(sub.TryTake(&out, &meta), UMX_OK);
  EXPECT_EQ(meta.stamp_ns, 5555ULL);
  EXPECT_EQ(meta.flags, UMX_FLAG_KEYFRAME);

  EXPECT_EQ(out.mission_id, in.mission_id);
  EXPECT_EQ(out.active, in.active);
  EXPECT_EQ(out.name, in.name);
  ASSERT_EQ(out.waypoints.size(), 2u);
  EXPECT_DOUBLE_EQ(out.waypoints[0].x, 1.25);
  EXPECT_EQ(out.waypoints[1].kind, SensorKind::kCam);
  EXPECT_EQ(out.raw_blob, in.raw_blob);
  EXPECT_EQ(out.home_xyz, in.home_xyz);
  EXPECT_EQ(out.flags_arr[0], -7);
  EXPECT_EQ(out.flags_arr[1], 1024);
  EXPECT_EQ(out.owner, in.owner);
  EXPECT_EQ(out.meta_tuple, in.meta_tuple);
  EXPECT_EQ(out.params, in.params);
  EXPECT_EQ(out.labels, in.labels);
  EXPECT_EQ(out.allowed_zones, in.allowed_zones);
  ASSERT_TRUE(out.note.has_value());
  EXPECT_EQ(*out.note, "zero-macro optional present");
  EXPECT_FALSE(out.timeout_s.has_value());

  // Zero-trust decode protection against malicious/corrupted buffers:
  // 1) Bogus 0xFFFFFFFF string length -> must NOT OOM; returns false!
  uint8_t evil[8] = {0xFFu, 0xFFu, 0xFFu, 0xFFu, 'a', 'b', 'c', 'd'};
  std::string decoded_evil;
  EXPECT_FALSE(umx::Codec<std::string>::Decode(evil, sizeof(evil), &decoded_evil));
  // 2) Truncated MissionPlan buffer -> returns false!
  uint8_t trunc[12]{};
  MissionPlan decoded_trunc{};
  EXPECT_FALSE(umx::Codec<MissionPlan>::Decode(trunc, sizeof(trunc), &decoded_trunc));
  // 3) Trailing garbage byte -> rejected!
  uint8_t extra[8]{};
  uint32_t enc_len = 0u;
  ASSERT_TRUE(umx::Codec<uint32_t>::Encode(123u, extra, sizeof(extra), &enc_len));
  ASSERT_EQ(enc_len, 4u);
  uint32_t out_u32 = 0u;
  EXPECT_FALSE(umx::Codec<uint32_t>::Decode(extra, 5u, &out_u32));
  EXPECT_TRUE(umx::Codec<uint32_t>::Decode(extra, 4u, &out_u32));
  EXPECT_EQ(out_u32, 123u);
}

#if UMX_ENABLE_SHM
TEST(UmxSerializationTest, CrossProcessShmZeroMacroStlAggregate) {
  const std::string dom = UniqueSerDomain("shm_agg");
  umx::NodeOptions nopts{};
  nopts.domain = dom.c_str();

  auto qos = umx::EncodedTopic<MissionPlan>::DefaultQos();
  qos.scope = umx::Scope::kMachine;
  qos.durability = umx::Durability::kTransientLocal;
  const umx::EncodedTopic<MissionPlan> kMission("/shm/mission", qos);

  umx::Node parent_node(nopts);
  ASSERT_TRUE(parent_node.valid());
  auto pub = umx::AdvertiseEncoded(parent_node, kMission);
  ASSERT_TRUE(pub.valid());

  MissionPlan plan{};
  plan.mission_id = 777u;
  plan.name = "cross_proc_zero_macro";
  plan.waypoints = {{3.0, 4.0, 1.0f, SensorKind::kImu}};
  plan.note = "shm_ok";
  ASSERT_EQ(pub.Publish(plan), UMX_OK);

  const pid_t pid = ::fork();
  ASSERT_GE(pid, 0);
  if (pid == 0) {
    umx::Node child_node(nopts);
    auto sub = umx::SubscribeEncoded(child_node, kMission);
    if (!sub.valid()) ::_exit(10);
    MissionPlan got{};
    if (sub.Take(&got, 2000LL * umx::pal::kNsPerMs) != UMX_OK) ::_exit(11);
    if (got.mission_id != 777u || got.name != "cross_proc_zero_macro" ||
        got.waypoints.size() != 1u || !got.note.has_value() ||
        *got.note != "shm_ok") {
      ::_exit(12);
    }
    ::_exit(0);
  }

  int status = 0;
  ASSERT_EQ(::waitpid(pid, &status, 0), pid);
  EXPECT_TRUE(WIFEXITED(status));
  EXPECT_EQ(WEXITSTATUS(status), 0);
  pub.Close();
  (void)parent_node.UnlinkTopic("/shm/mission");
}
#endif
#endif  // __cplusplus >= 201703L

// ============================================================================
// 3. Tier 3 Standard IDL Adapter (FlatBuffers Zero-Copy TypedBytesView<Table>)
// ============================================================================

struct MockFbsLidarTable {
  uint32_t magic;
  uint32_t point_count;
  float range_m;
};

}  // namespace

namespace umx {
template <>
struct FlatBufferTraits<MockFbsLidarTable> {
  static constexpr uint32_t kTypeHash = 0xFB510001u;

  static bool Verify(const uint8_t *buf, size_t len) noexcept {
    if (!buf || len < sizeof(MockFbsLidarTable)) return false;
    MockFbsLidarTable hdr{};
    ::memcpy(&hdr, buf, sizeof(hdr));
    return hdr.magic == 0x46425331u && hdr.point_count <= 100000u;
  }

  static const MockFbsLidarTable *GetRoot(const uint8_t *buf) noexcept {
    return reinterpret_cast<const MockFbsLidarTable *>(buf);
  }
};
}  // namespace umx

namespace {

TEST(UmxSerializationTest, FlatBuffersZeroCopyTypedBytesViewAndVerifier) {
  umx::NodeOptions nopts{};
  const std::string dom = UniqueSerDomain("fbs_zc");
  nopts.domain = dom.c_str();
  umx::Node node(nopts);
  ASSERT_TRUE(node.valid());

  auto qos = umx::FlatBufferTopic<MockFbsLidarTable>::DefaultQos();
  qos.scope = umx::Scope::kProcess;
  const umx::FlatBufferTopic<MockFbsLidarTable> kLidar("/sensor/lidar_fbs", qos);

  auto pub = umx::AdvertiseFlatBuffer(node, kLidar);
  auto sub1 = umx::SubscribeFlatBuffer(node, kLidar);
  auto sub2 = umx::SubscribeFlatBuffer(node, kLidar);
  ASSERT_TRUE(pub.valid() && sub1.valid() && sub2.valid());

  MockFbsLidarTable valid_tbl{0x46425331u, 1024u, 45.5f};
  ASSERT_EQ(pub.PublishBuffer(reinterpret_cast<const uint8_t *>(&valid_tbl),
                              sizeof(valid_tbl), 9001ULL),
            UMX_OK);

  // Zero-copy read by both subscribers: exact same shared memory pointer, 0 malloc!
  umx::TypedBytesView<MockFbsLidarTable> v1, v2;
  ASSERT_EQ(sub1.TryTakeView(&v1), UMX_OK);
  ASSERT_EQ(sub2.TryTakeView(&v2), UMX_OK);
  EXPECT_EQ(v1.bytes(), v2.bytes());
  EXPECT_EQ(v1->point_count, 1024u);
  EXPECT_FLOAT_EQ(v1->range_m, 45.5f);
  EXPECT_EQ(v1.meta().stamp_ns, 9001ULL);
  v1.Release();
  v2.Release();

  // Corrupted FlatBuffer payload -> Verifier rejects with UMX_ERR_CORRUPTED!
  MockFbsLidarTable bad_tbl{0xBAD00000u, 999999u, 0.0f};
  ASSERT_EQ(pub.PublishBuffer(reinterpret_cast<const uint8_t *>(&bad_tbl),
                              sizeof(bad_tbl)),
            UMX_OK);
  EXPECT_EQ(sub1.TryTakeView(&v1), UMX_ERR_CORRUPTED);
  EXPECT_FALSE(v1.valid());
}

// ============================================================================
// 4. Tier 0 Process-Local ObjectRing<T> (Function Pointers, Lambdas, Move-Only)
// ============================================================================

struct TrackedCallbackTask {
  static std::atomic<int> live_instances;

  uint32_t task_id{0u};
  std::string label;
  int (*raw_fn)(int){nullptr};
  std::function<int(int)> closure;

  TrackedCallbackTask() { live_instances.fetch_add(1); }
  TrackedCallbackTask(uint32_t id, std::string l, int (*rf)(int),
                      std::function<int(int)> c)
      : task_id(id), label(std::move(l)), raw_fn(rf), closure(std::move(c)) {
    live_instances.fetch_add(1);
  }
  TrackedCallbackTask(const TrackedCallbackTask &o)
      : task_id(o.task_id), label(o.label), raw_fn(o.raw_fn), closure(o.closure) {
    live_instances.fetch_add(1);
  }
  TrackedCallbackTask(TrackedCallbackTask &&o) noexcept
      : task_id(o.task_id),
        label(std::move(o.label)),
        raw_fn(o.raw_fn),
        closure(std::move(o.closure)) {
    live_instances.fetch_add(1);
  }
  TrackedCallbackTask &operator=(const TrackedCallbackTask &) = default;
  TrackedCallbackTask &operator=(TrackedCallbackTask &&) noexcept = default;
  ~TrackedCallbackTask() { live_instances.fetch_sub(1); }
};

std::atomic<int> TrackedCallbackTask::live_instances{0};

int DoubleIt(int x) { return x * 2; }

TEST(UmxSerializationTest, LocalObjectRingFunctionPointersLifecycleAndGroups) {
  TrackedCallbackTask::live_instances.store(0);
  {
    umx::LocalChannelConfig cfg{};
    cfg.queue_depth = 4u;
    cfg.overflow = umx::OverflowPolicy::kOverwriteOldest;
    cfg.durability = umx::Durability::kVolatile;
    cfg.retention = umx::RetentionPolicy::kAtLeastOneConsumed;

    umx::ObjectRing<TrackedCallbackTask> ring(cfg);
    ASSERT_TRUE(ring.valid());

    // Competing strict group (2 workers) + best-effort stalled observer on same ring!
    umx::SubscribeOptions g_opts{};
    g_opts.delivery = umx::DeliveryMode::kStrict;
    g_opts.group_id = 10u;

    umx::SubscribeOptions be_opts{};
    be_opts.delivery = umx::DeliveryMode::kBestEffort;

    umx::ObjectReader<TrackedCallbackTask> w1, w2, obs;
    ASSERT_EQ(w1.Bind(ring, g_opts), UMX_OK);
    ASSERT_EQ(w2.Bind(ring, g_opts), UMX_OK);
    ASSERT_EQ(obs.Bind(ring, be_opts), UMX_OK);

    // Fill queue_depth=4 -> 5th returns UMX_ERR_FULL due to strict group!
    for (uint32_t i = 0; i < 4u; ++i) {
      int bias = static_cast<int>(i * 10u);
      ASSERT_EQ(ring.Publish(TrackedCallbackTask(
                    i, "job_" + std::to_string(i), &DoubleIt,
                    [bias](int v) { return v + bias; })),
                UMX_OK);
    }
    EXPECT_EQ(ring.Publish(TrackedCallbackTask(99u, "overflow", &DoubleIt,
                                               [](int v) { return v; })),
              UMX_ERR_FULL);

    // Workers alternate consuming 0..3; verify raw fn ptr & std::function work!
    for (uint32_t i = 0; i < 4u; ++i) {
      TrackedCallbackTask got;
      auto &worker = (i % 2u == 0u) ? w1 : w2;
      ASSERT_EQ(worker.TryTake(&got), UMX_OK);
      EXPECT_EQ(got.task_id, i);
      EXPECT_EQ(got.label, "job_" + std::to_string(i));
      ASSERT_NE(got.raw_fn, nullptr);
      EXPECT_EQ(got.raw_fn(5), 10);
      EXPECT_EQ(got.closure(5), 5 + static_cast<int>(i * 10u));
    }

    // Ring drained by strict group while best-effort obs stayed stalled -> pub flows!
    for (uint32_t i = 4u; i < 12u; ++i) {
      ASSERT_EQ(ring.Publish(TrackedCallbackTask(i, "next", &DoubleIt,
                                                 [](int v) { return v; })),
                UMX_OK);
      TrackedCallbackTask got;
      ASSERT_EQ(w1.TryTake(&got), UMX_OK);
      EXPECT_EQ(got.task_id, i);
    }

    // Stalled best-effort observer dropped old items without stalling publisher.
    TrackedCallbackTask obs_got;
    ASSERT_EQ(obs.TryTake(&obs_got), UMX_OK);
    EXPECT_GT(obs.dropped_count(), 0u);
  }
  // Exact 0 leaked C++ objects after ring teardown!
  EXPECT_EQ(TrackedCallbackTask::live_instances.load(), 0);
}

TEST(UmxSerializationTest, LocalObjectRingMoveOnlyUniquePtr) {
  umx::LocalChannelConfig cfg{};
  cfg.queue_depth = 4u;
  cfg.overflow = umx::OverflowPolicy::kRejectNew;
  cfg.durability = umx::Durability::kVolatile;

  umx::ObjectRing<std::unique_ptr<int>> ring(cfg);
  ASSERT_TRUE(ring.valid());

  umx::ObjectReader<std::unique_ptr<int>> reader;
  ASSERT_EQ(reader.Bind(ring), UMX_OK);

  ASSERT_EQ(ring.Publish(std::unique_ptr<int>(new int(1234))), UMX_OK);
  ASSERT_EQ(ring.Publish(std::unique_ptr<int>(new int(5678))), UMX_OK);

  std::unique_ptr<int> out;
  ASSERT_EQ(reader.TryTakeMove(&out), UMX_OK);
  ASSERT_NE(out, nullptr);
  EXPECT_EQ(*out, 1234);

  ASSERT_EQ(reader.TryTakeMove(&out), UMX_OK);
  ASSERT_NE(out, nullptr);
  EXPECT_EQ(*out, 5678);
  EXPECT_EQ(reader.TryTakeMove(&out), UMX_ERR_EMPTY);
}

}  // namespace
