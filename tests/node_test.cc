#include <gtest/gtest.h>

#include <umx/node.h>
#include <umx/topic.h>
#include <umx/umx_c.h>
#include <umx_pal/pal.h>

#include <atomic>
#include <chrono>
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

struct ImuV1 {
  static constexpr uint32_t kSchemaVersion = 1u;
  uint32_t seq_id;
  float accel[3];
};
UMX_ASSERT_WIRE_POD(ImuV1, 16);

struct ImuV2 {
  static constexpr uint32_t kSchemaVersion = 2u;
  uint32_t seq_id;
  float accel[3];
};
UMX_ASSERT_WIRE_POD(ImuV2, 16);

struct ImuNamed {
  static constexpr uint32_t kSchemaVersion = 3u;
  static constexpr const char *kTypeName = "umx.test.ImuNamed";
  uint64_t stamp_ticks;
  int32_t gyro_xyz[3];
  uint32_t flags;
};
UMX_ASSERT_WIRE_POD(ImuNamed, 24);

struct VarTelemetry {
  uint32_t device_id;
  uint32_t sample_count;
  int32_t samples[16];
};

}  // namespace

namespace umx {

template <>
struct Codec<VarTelemetry> {
  static constexpr Encoding kEncoding = Encoding::kUmxPod;
  static constexpr uint32_t kTypeHash = 0x77AA5511u;

  static size_t MaxEncodedSize(const VarTelemetry & /*msg*/) noexcept {
    // Deliberately generous upper bound (512 B) to exercise Shrink-on-Send!
    return 512u;
  }

  static bool Encode(const VarTelemetry &msg, void *dst, size_t cap,
                     uint32_t *out_len) noexcept {
    if (msg.sample_count > 16u) return false;
    const uint32_t needed =
        static_cast<uint32_t>(8u + msg.sample_count * sizeof(int32_t));
    if (cap < needed) return false;
    auto *p = static_cast<uint8_t *>(dst);
    ::memcpy(p, &msg.device_id, 4u);
    ::memcpy(p + 4u, &msg.sample_count, 4u);
    if (msg.sample_count > 0u) {
      ::memcpy(p + 8u, msg.samples, msg.sample_count * sizeof(int32_t));
    }
    *out_len = needed;
    return true;
  }

  static bool Decode(const void *src, size_t len,
                     VarTelemetry *out_msg) noexcept {
    if (!src || !out_msg || len < 8u) return false;
    const auto *p = static_cast<const uint8_t *>(src);
    uint32_t dev = 0u;
    uint32_t cnt = 0u;
    ::memcpy(&dev, p, 4u);
    ::memcpy(&cnt, p + 4u, 4u);
    if (cnt > 16u || len != 8u + cnt * sizeof(int32_t)) return false;
    out_msg->device_id = dev;
    out_msg->sample_count = cnt;
    if (cnt > 0u) {
      ::memcpy(out_msg->samples, p + 8u, cnt * sizeof(int32_t));
    }
    return true;
  }
};

}  // namespace umx

namespace {

std::string MakeUniqueDomain(const char *tag) {
  static std::atomic<uint32_t> counter{1u};
  char buf[64];
  std::snprintf(buf, sizeof(buf), "nt_%s_%u", tag,
                counter.fetch_add(1u, std::memory_order_relaxed));
  return std::string(buf);
}

#if UMX_ENABLE_SHM
struct ScopedTempDir {
  std::string path;

  explicit ScopedTempDir(const char *tag) {
    static std::atomic<uint32_t> seq{1u};
    char buf[128];
    std::snprintf(buf, sizeof(buf), "/tmp/umx_node_%s_%u_%u", tag,
                  static_cast<unsigned>(::getpid()),
                  seq.fetch_add(1u, std::memory_order_relaxed));
    path = buf;
    ::mkdir(path.c_str(), 0700);
  }

  ~ScopedTempDir() {
    // Best-effort cleanup of test directory tree.
    char cmd[256];
    std::snprintf(cmd, sizeof(cmd), "rm -rf '%s'", path.c_str());
    const int rc = std::system(cmd);
    (void)rc;
  }
};
#endif

// ============================================================================
// 1. TypeHash<T> compile-time determinism, C ABI parity, and mismatch detection
// ============================================================================

TEST(UmxNodeTest, TypeHashAndMismatchProtection) {
  constexpr uint32_t h1 = umx::TypeHash<ImuV1>();
  constexpr uint32_t h2 = umx::TypeHash<ImuV2>();
  constexpr uint32_t h_named = umx::TypeHash<ImuNamed>();

  EXPECT_NE(h1, 0u);
  EXPECT_NE(h2, 0u);
  EXPECT_NE(h1, h2);
  EXPECT_EQ(h_named, umx_type_hash("umx.test.ImuNamed", sizeof(ImuNamed),
                                   alignof(ImuNamed), 3u));

  const std::string dom = MakeUniqueDomain("type");
  umx::NodeOptions opts{};
  opts.domain = dom.c_str();
  umx::Node node(opts);
  ASSERT_TRUE(node.valid());

  umx::TopicQos qos{};
  qos.scope = umx::Scope::kProcess;
  qos.queue_depth = 4u;

  const umx::Topic<ImuV1> kImuV1("/sensor/type_check", qos);
  const umx::Topic<ImuV2> kImuV2("/sensor/type_check", qos);

  auto pub = node.Advertise(kImuV1);
  ASSERT_TRUE(pub.valid());

  // Different schema version on same path must fail with UMX_ERR_TYPE_MISMATCH.
  auto bad_sub = node.Subscribe(kImuV2);
  EXPECT_FALSE(bad_sub.valid());
  EXPECT_EQ(bad_sub.error(), UMX_ERR_TYPE_MISMATCH);

  // Opening as BytesTopic (ZeroCopyRing) on an InlineRing path -> QOS_MISMATCH.
  umx::BytesTopicQos bqos{};
  bqos.scope = umx::Scope::kProcess;
  auto bad_bsub = node.SubscribeBytes("/sensor/type_check", bqos);
  EXPECT_FALSE(bad_bsub.valid());
  EXPECT_EQ(bad_bsub.error(), UMX_ERR_QOS_MISMATCH);

  // Matching type attaches cleanly.
  auto good_sub = node.Subscribe(kImuV1);
  EXPECT_TRUE(good_sub.valid());
}

// ============================================================================
// 2. Intra-process Pub/Sub, Loan<T>, TransientLocal, Domain Isolation & TSan
// ============================================================================

TEST(UmxNodeTest, IntraProcessPubSubLoanAndDomainIsolation) {
  const std::string dom_a = MakeUniqueDomain("domA");
  const std::string dom_b = MakeUniqueDomain("domB");

  umx::NodeOptions opts_a{};
  opts_a.domain = dom_a.c_str();
  opts_a.source_id = 42u;
  umx::Node node_a1(opts_a);
  umx::Node node_a2(opts_a);

  umx::NodeOptions opts_b{};
  opts_b.domain = dom_b.c_str();
  umx::Node node_b(opts_b);

  ASSERT_TRUE(node_a1 && node_a2 && node_b);

  umx::TopicQos qos{};
  qos.scope = umx::Scope::kProcess;
  qos.queue_depth = 4u;
  qos.durability = umx::Durability::kTransientLocal;
  const umx::Topic<ImuV1> kTopic("/imu/main", qos);

  // Publish + Loan(Discard + Send) on node_a1, then close publisher before sub joins.
  {
    auto pub = node_a1.Advertise(kTopic);
    ASSERT_TRUE(pub);

    ImuV1 s0{10u, {1.0f, 2.0f, 3.0f}};
    ASSERT_EQ(pub.Publish(s0, 1000u, UMX_FLAG_KEYFRAME), UMX_OK);

    // Discarded loan must NOT be visible to subscribers.
    {
      auto discarded = pub.LoanSample();
      ASSERT_TRUE(discarded);
      discarded->seq_id = 999u;
      discarded.Discard();
    }

    // Committed loan becomes the latest TransientLocal sample.
    auto loan = pub.LoanSample();
    ASSERT_TRUE(loan);
    loan->seq_id = 20u;
    loan->accel[0] = 4.5f;
    loan->accel[1] = 5.5f;
    loan->accel[2] = 6.5f;
    ASSERT_EQ(loan.Send(2000u, 0u), UMX_OK);
  }

  // Late-joining subscriber on node_a2 sees the TransientLocal sample (seq_id=20)!
  auto sub_a = node_a2.Subscribe(kTopic);
  ASSERT_TRUE(sub_a);
  EXPECT_TRUE(sub_a.HasData());
  ImuV1 out{};
  umx::SampleMeta meta{};
  ASSERT_EQ(sub_a.TryTake(&out, &meta), UMX_OK);
  EXPECT_EQ(out.seq_id, 20u);
  EXPECT_FLOAT_EQ(out.accel[0], 4.5f);
  EXPECT_EQ(meta.stamp_ns, 2000u);
  EXPECT_EQ(meta.source_id, 42u);

  // Domain B is strictly isolated: sees nothing on the same topic name.
  auto sub_b = node_b.Subscribe(kTopic);
  ASSERT_TRUE(sub_b);
  EXPECT_FALSE(sub_b.HasData());
  EXPECT_EQ(sub_b.TryTake(&out), UMX_ERR_EMPTY);

  // Cross-thread blocking Take() + concurrent Node::Advertise on same Node (TSan test).
  std::thread producer([&]() {
    auto p = node_a1.Advertise(kTopic);
    ASSERT_TRUE(p);
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    ImuV1 s{30u, {7.0f, 8.0f, 9.0f}};
    ASSERT_EQ(p.Publish(s, 3000u), UMX_OK);
  });
  std::thread concurrent_opener([&]() {
    auto p2 = node_a1.Advertise<ImuV1>("/imu/concurrent_tsan", qos);
    EXPECT_TRUE(p2);
  });

  ASSERT_EQ(sub_a.Take(&out, 500LL * static_cast<int64_t>(umx::pal::kNsPerMs),
                       &meta),
            UMX_OK);
  EXPECT_EQ(out.seq_id, 30u);
  EXPECT_EQ(meta.stamp_ns, 3000u);

  producer.join();
  concurrent_opener.join();
}

// ============================================================================
// 3. TopicGroup<T> & Node::ListTopics prefix boundary + deadlock-free callback
// ============================================================================

TEST(UmxNodeTest, TopicGroupAndListTopicsPrefixBoundary) {
  const std::string dom = MakeUniqueDomain("grp");
  umx::NodeOptions opts{};
  opts.domain = dom.c_str();
  umx::Node node(opts);
  ASSERT_TRUE(node);

  umx::TopicQos qos{};
  qos.scope = umx::Scope::kProcess;
  qos.queue_depth = 4u;

  const umx::TopicGroup<ImuV1> kImu("/sensor/imu", qos);
  auto p0 = node.Advertise(kImu[0]);
  auto p1 = node.Advertise(kImu[1]);
  auto p_aux = node.Advertise(kImu["aux"]);
  // Decoy sibling sharing string prefix without path-segment boundary!
  auto p_decoy = node.Advertise<ImuV1>("/sensor/imu_raw", qos);
  ASSERT_TRUE(p0 && p1 && p_aux && p_decoy);

  ASSERT_EQ(p0.Publish(ImuV1{100u, {1, 0, 0}}), UMX_OK);
  ASSERT_EQ(p1.Publish(ImuV1{101u, {0, 1, 0}}), UMX_OK);
  ASSERT_EQ(p_aux.Publish(ImuV1{102u, {0, 0, 1}}), UMX_OK);

  struct ListCtx {
    umx::Node *node;
    std::vector<std::string> found;
    int raw_sub_ok{0};
  } ctx{&node, {}, 0};

  const umx_err rc = node.ListTopics(
      "/sensor/imu",
      [](const umx::TopicInfo *info, void *raw) -> bool {
        auto *c = static_cast<ListCtx *>(raw);
        c->found.emplace_back(info->topic);
        // Verify calling SubscribeRaw inside ListTopics callback does NOT deadlock!
        auto rsub = c->node->SubscribeRaw(info->topic);
        if (rsub.valid() && rsub.HasData()) {
          ++c->raw_sub_ok;
        }
        return true;
      },
      &ctx);
  ASSERT_EQ(rc, UMX_OK);
  EXPECT_EQ(ctx.found.size(), 3u);
  EXPECT_EQ(ctx.raw_sub_ok, 3);

  bool saw_0 = false, saw_1 = false, saw_aux = false, saw_decoy = false;
  for (const auto &t : ctx.found) {
    if (t == "/sensor/imu/0") saw_0 = true;
    if (t == "/sensor/imu/1") saw_1 = true;
    if (t == "/sensor/imu/aux") saw_aux = true;
    if (t == "/sensor/imu_raw") saw_decoy = true;
  }
  EXPECT_TRUE(saw_0);
  EXPECT_TRUE(saw_1);
  EXPECT_TRUE(saw_aux);
  EXPECT_FALSE(saw_decoy);

  // Verify early stop when callback returns false.
  int early_count = 0;
  ASSERT_EQ(node.ListTopics(
                "/",
                [](const umx::TopicInfo * /*info*/, void *raw) -> bool {
                  ++(*static_cast<int *>(raw));
                  return false;
                },
                &early_count),
            UMX_OK);
  EXPECT_EQ(early_count, 1);
}

// ============================================================================
// 4. Static Zero-Heap Buffer Registration (MCU / RTOS Pattern)
// ============================================================================

TEST(UmxNodeTest, StaticBufferRegistration) {
  const std::string dom = MakeUniqueDomain("static");
  umx::NodeOptions opts{};
  opts.domain = dom.c_str();
  umx::Node node(opts);
  ASSERT_TRUE(node);

  // Static InlineRing
  alignas(64) static uint8_t s_inline_buf[1024];
  umx::InlineRingConfig icfg{};
  icfg.type_hash = umx::TypeHash<ImuV1>();
  icfg.payload_size = sizeof(ImuV1);
  icfg.payload_align = alignof(ImuV1);
  icfg.queue_depth = 4u;
  ASSERT_LE(umx::InlineRing::RequiredBytes(icfg), sizeof(s_inline_buf));

  ASSERT_EQ(node.RegisterStaticInline("/mcu/imu", s_inline_buf,
                                      sizeof(s_inline_buf), icfg),
            UMX_OK);
  EXPECT_EQ(node.RegisterStaticInline("/mcu/imu", s_inline_buf,
                                      sizeof(s_inline_buf), icfg),
            UMX_ERR_EXIST);

  // Even default TopicQos (Scope::kMachine) binds to the pre-registered static buffer!
  umx::TopicQos tqos{};
  tqos.queue_depth = 4u;
  const umx::Topic<ImuV1> kMcuImu("/mcu/imu", tqos);
  auto pub = node.Advertise(kMcuImu);
  auto sub = node.Subscribe(kMcuImu);
  ASSERT_TRUE(pub && sub);
  ASSERT_EQ(pub.Publish(ImuV1{77u, {1.5f, 2.5f, 3.5f}}), UMX_OK);
  ImuV1 out{};
  ASSERT_EQ(sub.TryTake(&out), UMX_OK);
  EXPECT_EQ(out.seq_id, 77u);

  // Static ZeroCopyRing
  alignas(64) static uint8_t s_zc_buf[4096];
  umx::ZeroCopyRingConfig zcfg{};
  zcfg.queue_depth = 8u;
  zcfg.arena_bytes = 1024u;
  zcfg.payload_align = 16u;
  zcfg.max_subscribers = 2u;
  ASSERT_LE(umx::ZeroCopyRing::RequiredBytes(zcfg), sizeof(s_zc_buf));

  ASSERT_EQ(node.RegisterStaticZeroCopy("/mcu/blob", s_zc_buf, sizeof(s_zc_buf),
                                        zcfg),
            UMX_OK);
  umx::BytesTopicQos bqos{};
  bqos.queue_depth = 8u;
  bqos.arena_bytes = 1024u;
  bqos.payload_align = 16u;
  bqos.max_subscribers = 2u;
  auto bpub = node.AdvertiseBytes("/mcu/blob", bqos);
  auto bsub = node.SubscribeBytes("/mcu/blob", bqos);
  ASSERT_TRUE(bpub && bsub);
  const char msg[] = "static_zc_ok";
  ASSERT_EQ(bpub.Publish(msg, sizeof(msg)), UMX_OK);
  umx::BytesView view;
  ASSERT_EQ(bsub.TryTakeView(&view), UMX_OK);
  ASSERT_EQ(view.size(), sizeof(msg));
  EXPECT_EQ(::memcmp(view.data(), msg, sizeof(msg)), 0);
}

// ============================================================================
// 5. BytesPub/Sub + Codec<T> Zero-Extra-Copy + BytesView Outlives Node (ASan!)
// ============================================================================

TEST(UmxNodeTest, BytesCodecZeroExtraCopyAndViewOutlivesNode) {
  const std::string dom = MakeUniqueDomain("bytes");
  umx::BytesView surviving_view;

  {
    umx::NodeOptions opts{};
    opts.domain = dom.c_str();
    opts.source_id = 88u;
    umx::Node node(opts);
    ASSERT_TRUE(node);

    umx::BytesTopicQos qos{};
    qos.scope = umx::Scope::kProcess;
    qos.queue_depth = 8u;
    qos.arena_bytes = 2048u;
    qos.payload_align = 8u;
    qos.encoding = umx::Codec<VarTelemetry>::kEncoding;
    const umx::BytesTopic kTel("/diag/telemetry", qos,
                               umx::Codec<VarTelemetry>::kTypeHash);

    auto pub = node.AdvertiseBytes(kTel);
    auto sub = node.SubscribeBytes(kTel);
    ASSERT_TRUE(pub && sub);

    // Publish 8 messages: MaxEncodedSize is 512 B (8*512=4096 > 2048 arena!),
    // so all 8 fitting simultaneously proves Shrink-on-Send works end-to-end!
    for (uint32_t i = 0; i < 8u; ++i) {
      VarTelemetry t{};
      t.device_id = 1000u + i;
      t.sample_count = 3u;
      t.samples[0] = static_cast<int32_t>(i);
      t.samples[1] = static_cast<int32_t>(i * 2);
      t.samples[2] = static_cast<int32_t>(i * 3);
      ASSERT_EQ(pub.PublishEncoded(t, 5000u + i), UMX_OK);
    }

    for (uint32_t i = 0; i < 7u; ++i) {
      VarTelemetry dec{};
      umx::SampleMeta meta{};
      ASSERT_EQ(sub.TryTakeDecoded(&dec, &meta), UMX_OK);
      EXPECT_EQ(dec.device_id, 1000u + i);
      EXPECT_EQ(dec.sample_count, 3u);
      EXPECT_EQ(dec.samples[2], static_cast<int32_t>(i * 3));
      EXPECT_EQ(meta.stamp_ns, 5000u + i);
      EXPECT_EQ(meta.source_id, 88u);
    }

    // Hold the 8th message as a raw BytesView while Node, pub, and sub are destroyed!
    ASSERT_EQ(sub.TryTakeView(&surviving_view), UMX_OK);
    ASSERT_TRUE(surviving_view.valid());
  }

  // Node, publisher, and subscriber are all destroyed — BytesView MUST remain valid!
  VarTelemetry last{};
  ASSERT_TRUE(umx::Codec<VarTelemetry>::Decode(
      surviving_view.data(), surviving_view.size(), &last));
  EXPECT_EQ(last.device_id, 1007u);
  EXPECT_EQ(last.sample_count, 3u);
  EXPECT_EQ(last.samples[2], 21);
  surviving_view.Release();
  EXPECT_FALSE(surviving_view.valid());
}

// ============================================================================
// 6. Type-Erased RawPublisher / RawSubscriber Auto-Detection (Bridge Pattern)
// ============================================================================

TEST(UmxNodeTest, RawPubSubAutoDetectsInlineAndZeroCopy) {
  const std::string dom = MakeUniqueDomain("raw");
  umx::NodeOptions opts{};
  opts.domain = dom.c_str();
  umx::Node node(opts);
  ASSERT_TRUE(node);

  // Inline topic with Scope::kProcess + custom flags
  umx::TopicQos iqos{};
  iqos.scope = umx::Scope::kProcess;
  iqos.queue_depth = 4u;
  auto ipub = node.Advertise<ImuV1>("/bridge/imu", iqos);
  ASSERT_TRUE(ipub);

  // ZeroCopy topic
  umx::BytesTopicQos bqos{};
  bqos.scope = umx::Scope::kProcess;
  bqos.queue_depth = 4u;
  bqos.arena_bytes = 2048u;
  bqos.encoding = umx::Encoding::kProtobuf;
  auto bpub = node.AdvertiseBytes("/bridge/image", bqos, 0xABCD1234u);
  ASSERT_TRUE(bpub);

  // RawSubscriber opens both WITHOUT knowing their types or channel modes.
  auto rsub_inline = node.SubscribeRaw("/bridge/imu");
  auto rsub_zc = node.SubscribeRaw("/bridge/image");
  ASSERT_TRUE(rsub_inline && rsub_zc);

  EXPECT_EQ(rsub_inline.mode(), umx::ChannelMode::kInline);
  EXPECT_EQ(rsub_zc.mode(), umx::ChannelMode::kZeroCopy);

  const umx::TopicInfo info_i = rsub_inline.Info();
  EXPECT_STREQ(info_i.topic, "/bridge/imu");
  EXPECT_EQ(info_i.mode, umx::ChannelMode::kInline);
  EXPECT_EQ(info_i.type_hash, umx::TypeHash<ImuV1>());
  EXPECT_EQ(info_i.payload_size, sizeof(ImuV1));
  EXPECT_EQ(info_i.active_pubs, 1u);
  EXPECT_EQ(info_i.active_subs, 1u);

  const umx::TopicInfo info_z = rsub_zc.Info();
  EXPECT_STREQ(info_z.topic, "/bridge/image");
  EXPECT_EQ(info_z.mode, umx::ChannelMode::kZeroCopy);
  EXPECT_EQ(info_z.encoding, umx::Encoding::kProtobuf);
  EXPECT_EQ(info_z.type_hash, 0xABCD1234u);

  // Publish on InlineRing with UMX_FLAG_REMOTE.
  const ImuV1 sample{555u, {1.0f, -2.0f, 3.0f}};
  ASSERT_EQ(ipub.Publish(sample, 12345u, UMX_FLAG_REMOTE), UMX_OK);

  // Buffer too small -> UMX_ERR_NO_MEM + exact payload_len reported, sample preserved!
  uint8_t tiny[4]{};
  umx::SampleMeta meta{};
  EXPECT_EQ(rsub_inline.TryTake(tiny, sizeof(tiny), &meta), UMX_ERR_NO_MEM);
  EXPECT_EQ(meta.payload_len, sizeof(ImuV1));

  // TryTakeView on InlineRing returns UMX_ERR_UNSUPPORTED.
  umx::BytesView bv;
  EXPECT_EQ(rsub_inline.TryTakeView(&bv), UMX_ERR_UNSUPPORTED);

  // Retry with full buffer succeeds and preserves UMX_FLAG_REMOTE.
  ImuV1 raw_out{};
  ASSERT_EQ(rsub_inline.TryTake(&raw_out, sizeof(raw_out), &meta), UMX_OK);
  EXPECT_EQ(raw_out.seq_id, 555u);
  EXPECT_EQ(meta.flags, UMX_FLAG_REMOTE);
  EXPECT_EQ(meta.stamp_ns, 12345u);

  // Publish variable-length frame on ZeroCopyRing and read both via TryTakeView and TryTake.
  const char frame1[] = "zero_copy_bridge_frame_1";
  const char frame2[] = "copy_bridge_frame_2";
  ASSERT_EQ(bpub.Publish(frame1, sizeof(frame1), 7001u, UMX_FLAG_KEYFRAME),
            UMX_OK);
  ASSERT_EQ(bpub.Publish(frame2, sizeof(frame2), 7002u, 0u), UMX_OK);

  ASSERT_EQ(rsub_zc.TryTakeView(&bv), UMX_OK);
  EXPECT_EQ(bv.size(), sizeof(frame1));
  EXPECT_EQ(::memcmp(bv.data(), frame1, sizeof(frame1)), 0);
  EXPECT_EQ(bv.meta().flags, UMX_FLAG_KEYFRAME);
  bv.Release();

  char copy_buf[64]{};
  ASSERT_EQ(rsub_zc.TryTake(copy_buf, sizeof(copy_buf), &meta), UMX_OK);
  EXPECT_EQ(meta.payload_len, sizeof(frame2));
  EXPECT_STREQ(copy_buf, frame2);

  // Non-existent topic returns UMX_ERR_NOT_FOUND.
  auto missing = node.SubscribeRaw("/bridge/does_not_exist");
  EXPECT_FALSE(missing.valid());
  EXPECT_EQ(missing.error(), UMX_ERR_NOT_FOUND);
}

// ============================================================================
// 7. Cross-Process SHM Node Pub/Sub + Raw Discovery + UnlinkTopic
// ============================================================================

#if UMX_ENABLE_SHM
TEST(UmxNodeTest, CrossProcessShmNodeTopicsAndDiscovery) {
  ScopedTempDir tmp("shm");
  const std::string dom = MakeUniqueDomain("xproc");

  umx::NodeOptions opts{};
  opts.domain = dom.c_str();
  opts.shm_dir = tmp.path.c_str();
  opts.source_id = 7u;

  umx::TopicQos iqos{};
  iqos.scope = umx::Scope::kMachine;
  iqos.queue_depth = 4u;
  iqos.durability = umx::Durability::kTransientLocal;
  const umx::Topic<ImuNamed> kImu("/xproc/imu", iqos);

  umx::BytesTopicQos bqos{};
  bqos.scope = umx::Scope::kExportable;
  bqos.queue_depth = 4u;
  bqos.arena_bytes = 4096u;
  const umx::BytesTopic kBlob("/xproc/blob", bqos, 0xCAFE0001u);

  {
    umx::Node parent_node(opts);
    ASSERT_TRUE(parent_node);

    auto ipub = parent_node.Advertise(kImu);
    auto bpub = parent_node.AdvertiseBytes(kBlob);
    ASSERT_TRUE(ipub && bpub);

    ImuNamed sample{987654321ULL, {11, -22, 33}, 0x5Au};
    ASSERT_EQ(ipub.Publish(sample, 44444u, UMX_FLAG_KEYFRAME), UMX_OK);

    const char blob_payload[] = "hello_across_shm_process_boundary";
    ASSERT_EQ(bpub.Publish(blob_payload, sizeof(blob_payload), 55555u,
                           UMX_FLAG_REMOTE),
              UMX_OK);

    const pid_t pid = ::fork();
    ASSERT_GE(pid, 0);
    if (pid == 0) {
      umx::Node child_node(opts);
      if (!child_node) _exit(10);

      // 1. Discover both SHM topics via ListTopics.
      struct Disc {
        bool saw_imu{false};
        bool saw_blob{false};
        bool blob_exportable{false};
      } disc{};
      if (child_node.ListTopics(
              "/xproc",
              [](const umx::TopicInfo *info, void *raw) -> bool {
                auto *d = static_cast<Disc *>(raw);
                if (!info->is_shm) return false;
                if (::strcmp(info->topic, "/xproc/imu") == 0) {
                  d->saw_imu = (info->mode == umx::ChannelMode::kInline &&
                                info->type_hash == umx::TypeHash<ImuNamed>());
                } else if (::strcmp(info->topic, "/xproc/blob") == 0) {
                  d->saw_blob = (info->mode == umx::ChannelMode::kZeroCopy &&
                                 info->type_hash == 0xCAFE0001u);
                  d->blob_exportable = (info->scope == umx::Scope::kExportable);
                }
                return true;
              },
              &disc) != UMX_OK) {
        _exit(11);
      }
      if (!disc.saw_imu || !disc.saw_blob || !disc.blob_exportable) _exit(12);

      // 2. Typed subscriber reads ImuNamed.
      auto isub = child_node.Subscribe(kImu);
      if (!isub) _exit(13);
      ImuNamed got{};
      umx::SampleMeta meta{};
      if (isub.Take(&got, 1000LL * static_cast<int64_t>(umx::pal::kNsPerMs),
                    &meta) != UMX_OK) {
        _exit(14);
      }
      if (got.stamp_ticks != 987654321ULL || got.gyro_xyz[1] != -22 ||
          meta.source_id != 7u || meta.flags != UMX_FLAG_KEYFRAME) {
        _exit(15);
      }

      // 3. BytesSubscriber reads zero-copy BytesView.
      auto bsub = child_node.SubscribeBytes(kBlob);
      if (!bsub) _exit(16);
      umx::BytesView bv;
      if (bsub.TakeView(&bv,
                        1000LL * static_cast<int64_t>(umx::pal::kNsPerMs)) !=
          UMX_OK) {
        _exit(17);
      }
      if (bv.size() != sizeof(blob_payload) ||
          ::memcmp(bv.data(), blob_payload, sizeof(blob_payload)) != 0 ||
          bv.meta().flags != UMX_FLAG_REMOTE) {
        _exit(18);
      }

      // 4. RawSubscriber auto-detects SHM InlineRing without type headers.
      auto rsub = child_node.SubscribeRaw("/xproc/imu");
      if (!rsub || rsub.mode() != umx::ChannelMode::kInline) _exit(19);
      ImuNamed raw_got{};
      if (rsub.TryTake(&raw_got, sizeof(raw_got)) != UMX_OK ||
          raw_got.stamp_ticks != 987654321ULL) {
        _exit(20);
      }

      _exit(0);
    }

    int status = 0;
    ASSERT_EQ(::waitpid(pid, &status, 0), pid);
    ASSERT_TRUE(WIFEXITED(status));
    EXPECT_EQ(WEXITSTATUS(status), 0);
  }

  // After all holders closed, UnlinkTopic removes the SHM backing files cleanly.
  umx::Node cleanup_node(opts);
  ASSERT_TRUE(cleanup_node);
  EXPECT_EQ(cleanup_node.UnlinkTopic("/xproc/imu"), UMX_OK);
  EXPECT_EQ(cleanup_node.UnlinkTopic("/xproc/blob"), UMX_OK);
}
#endif

}  // namespace
