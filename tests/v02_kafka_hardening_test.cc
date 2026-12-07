#include <gtest/gtest.h>

#include <atomic>
#include <cstdint>
#include <cstring>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include <umx/inline_ring.h>
#include <umx/node.h>
#include <umx/spsc_byte_ring.h>
#include <umx/topic.h>
#include <umx/zero_copy_ring.h>
#include <umx_pal/pal.h>

namespace {

struct KafkaMsg {
  uint32_t seq_val;
  uint32_t payload;
};
UMX_ASSERT_WIRE_POD(KafkaMsg, 8);

std::string UniqueDomain(const char *tag) {
  static std::atomic<uint32_t> counter{1};
  return std::string("umx_v02_s2_") + tag + "_" +
         std::to_string(counter.fetch_add(1u));
}

// ============================================================================
// 1. SpscByteRing (Zero-Sync BipBuffer) & PAL Hardening
// ============================================================================

TEST(UmxV02Step2Test, SpscByteRingEmptyWrapFullCapacityNoDeadlock) {
  umx::StaticSpscByteRing<64> ring;
  ASSERT_TRUE(ring.valid());
  EXPECT_TRUE(ring.Empty());
  EXPECT_EQ(ring.capacity(), 64u);

  // Write 40 bytes (offset 0..40) and consume all 40 (read_ = write_ = 40).
  uint8_t src[64];
  for (uint32_t i = 0; i < 64u; ++i) src[i] = static_cast<uint8_t>(i + 1u);
  ASSERT_TRUE(ring.WriteAll(src, 40u));
  EXPECT_EQ(ring.ReadableBytes(), 40u);

  uint8_t dst[64]{};
  ASSERT_EQ(ring.Read(dst, 40u), 40u);
  EXPECT_EQ(std::memcmp(src, dst, 40u), 0);
  EXPECT_TRUE(ring.Empty());

  // Now tail space is only 24 bytes (< 50), head space is 40 bytes (< 50).
  // Classic BipBuffers deadlock here; SpscByteRing wraps on empty up to full 64B!
  auto span = ring.Reserve(64u);
  ASSERT_TRUE(span.valid());
  EXPECT_EQ(span.capacity, 64u);
  std::memcpy(span.data, src, 64u);
  ring.Commit(span, 64u);
  EXPECT_EQ(ring.ReadableBytes(), 64u);

  // Full -> cannot reserve 1 byte.
  EXPECT_FALSE(ring.Reserve(1u).valid());

  std::memset(dst, 0, sizeof(dst));
  auto rspan = ring.Peek();
  ASSERT_TRUE(rspan.valid());
  EXPECT_EQ(rspan.size, 64u);
  std::memcpy(dst, rspan.data, rspan.size);
  ring.Consume(rspan, rspan.size);
  EXPECT_EQ(std::memcmp(src, dst, 64u), 0);
  EXPECT_TRUE(ring.Empty());
}

TEST(UmxV02Step2Test, SpscByteRingShrinkOnCommitAndConcurrentStress) {
  umx::StaticSpscByteRing<256> ring;

  // Verify Shrink-on-Commit returns unused bytes.
  {
    auto w = ring.Reserve(120u);
    ASSERT_TRUE(w.valid());
    w.data[0] = 0xAAu;
    w.data[1] = 0xBBu;
    ring.Commit(w, 2u);
    EXPECT_EQ(ring.ReadableBytes(), 2u);
    uint8_t out[2]{};
    ASSERT_EQ(ring.Read(out, 2u), 2u);
    EXPECT_EQ(out[0], 0xAAu);
    EXPECT_EQ(out[1], 0xBBu);
  }

  constexpr uint32_t kTotalBytes = 100000u;
  std::thread prod([&] {
    uint32_t sent = 0u;
    uint32_t state = 0x12345678u;
    uint8_t tmp[64];
    while (sent < kTotalBytes) {
      state = state * 1664525u + 1013904223u;
      uint32_t chunk = (state % 61u) + 1u;
      if (chunk > kTotalBytes - sent) chunk = kTotalBytes - sent;
      for (uint32_t i = 0; i < chunk; ++i) {
        tmp[i] = static_cast<uint8_t>((sent + i) & 0xFFu);
      }
      uint32_t off = 0u;
      uint32_t spin = 0u;
      while (off < chunk) {
        const uint32_t n = ring.WriteStream(tmp + off, chunk - off);
        if (n > 0u) {
          off += n;
          spin = 0u;
        } else {
          umx::pal::SpinBackoffStep(spin++);
        }
      }
      sent += chunk;
    }
  });

  uint32_t recvd = 0u;
  uint32_t spin = 0u;
  uint8_t rbuf[53];
  while (recvd < kTotalBytes) {
    const uint32_t n = ring.Read(rbuf, sizeof(rbuf));
    if (n == 0u) {
      umx::pal::SpinBackoffStep(spin++);
      continue;
    }
    spin = 0u;
    for (uint32_t i = 0; i < n; ++i) {
      ASSERT_EQ(rbuf[i], static_cast<uint8_t>((recvd + i) & 0xFFu))
          << "Mismatch at byte " << (recvd + i);
    }
    recvd += n;
  }
  prod.join();
  EXPECT_TRUE(ring.Empty());
}

TEST(UmxV02Step2Test, PalCondVarHugeDeadlineDoesNotOverflow) {
  umx::pal::Mutex mu;
  umx::pal::CondVar cv;
  bool ready = false;
  bool waiting = false;

  std::thread t([&] {
    {
      umx::pal::LockGuard<umx::pal::Mutex> lk(mu);
      cv.Wait(mu, [&] { return waiting; });
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    {
      umx::pal::LockGuard<umx::pal::Mutex> lk(mu);
      ready = true;
    }
    cv.NotifyOne();
  });

  {
    umx::pal::LockGuard<umx::pal::Mutex> lk(mu);
    waiting = true;
    cv.NotifyOne();
    // UINT64_MAX deadline must be clamped into safe slices without time_t overflow.
    EXPECT_TRUE(cv.WaitUntilNs(mu, UINT64_MAX, [&] { return ready; }));
  }
  t.join();
}

// ============================================================================
// 2. Same-Topic Mixed kStrict + kBestEffort (InlineRing & ZeroCopyRing)
// ============================================================================

TEST(UmxV02Step2Test, InlineSameTopicMixedStrictAndBestEffort) {
  umx::NodeOptions nopts{};
  const std::string dom = UniqueDomain("mixed_inline");
  nopts.domain = dom.c_str();
  umx::Node node(nopts);
  ASSERT_TRUE(node.valid());

  umx::TopicQos qos{};
  qos.queue_depth = 4u;
  qos.overflow = umx::OverflowPolicy::kOverwriteOldest;
  qos.durability = umx::Durability::kVolatile;
  qos.scope = umx::Scope::kProcess;

  auto pub = node.Advertise<KafkaMsg>("/mixed/events", qos);
  ASSERT_TRUE(pub.valid());

  // Sub 1: kBestEffort (stalls forever — must NEVER stall publisher!)
  umx::SubscribeOptions be_opts{};
  be_opts.delivery = umx::DeliveryMode::kBestEffort;
  be_opts.start_pos = umx::StartPosition::kFromCurrent;
  auto sub_be = node.Subscribe<KafkaMsg>("/mixed/events", qos, be_opts);
  ASSERT_TRUE(sub_be.valid());
  EXPECT_FALSE(sub_be.is_strict());

  // Sub 2: kStrict (must receive EVERY message from subscribe point onward!)
  umx::SubscribeOptions strict_opts{};
  strict_opts.delivery = umx::DeliveryMode::kStrict;
  strict_opts.start_pos = umx::StartPosition::kFromCurrent;
  auto sub_strict = node.Subscribe<KafkaMsg>("/mixed/events", qos, strict_opts);
  ASSERT_TRUE(sub_strict.valid());
  EXPECT_TRUE(sub_strict.is_strict());

  // Strict + kLatest is rejected as invalid contract.
  umx::SubscribeOptions bad_opts{};
  bad_opts.delivery = umx::DeliveryMode::kStrict;
  bad_opts.consume = umx::ConsumePolicy::kLatest;
  auto bad_sub = node.Subscribe<KafkaMsg>("/mixed/events", qos, bad_opts);
  EXPECT_FALSE(bad_sub.valid());
  EXPECT_EQ(bad_sub.error(), UMX_ERR_INVALID);

  // Fill queue_depth=4: 0..3 succeed, 4 hits UMX_ERR_FULL because sub_strict hasn't read!
  for (uint32_t i = 0; i < 4u; ++i) {
    EXPECT_EQ(pub.Publish(KafkaMsg{i, i * 10u}), UMX_OK);
  }
  EXPECT_EQ(pub.Publish(KafkaMsg{4u, 40u}), UMX_ERR_FULL);

  // Drain sub_strict while sub_be stays completely stalled -> publisher flows freely!
  for (uint32_t i = 0; i < 20u; ++i) {
    KafkaMsg m{};
    ASSERT_EQ(sub_strict.TryTake(&m), UMX_OK);
    EXPECT_EQ(m.seq_val, i);
    EXPECT_EQ(m.payload, i * 10u);
    if (i + 4u < 20u) {
      EXPECT_EQ(pub.Publish(KafkaMsg{i + 4u, (i + 4u) * 10u}), UMX_OK);
    }
  }
  EXPECT_EQ(sub_strict.dropped_count(), 0u);

  // Now stalled sub_be wakes up: skips old overwritten messages, counts drops accurately.
  KafkaMsg be_msg{};
  ASSERT_EQ(sub_be.TryTake(&be_msg), UMX_OK);
  EXPECT_EQ(be_msg.seq_val, 16u);
  EXPECT_EQ(sub_be.dropped_count(), 16u);

  // Close sub_strict -> topic reverts immediately to wait-free kOverwriteOldest!
  sub_strict.Close();
  for (uint32_t i = 20u; i < 50u; ++i) {
    EXPECT_EQ(pub.Publish(KafkaMsg{i, i * 10u}), UMX_OK);
  }
}

TEST(UmxV02Step2Test, InlineRejectNewWithBestEffortDebugMonitor) {
  umx::NodeOptions nopts{};
  const std::string dom = UniqueDomain("rj_debug");
  nopts.domain = dom.c_str();
  umx::Node node(nopts);

  umx::TopicQos qos{};
  qos.queue_depth = 4u;
  qos.overflow = umx::OverflowPolicy::kRejectNew;
  qos.durability = umx::Durability::kTransientLocal;
  qos.scope = umx::Scope::kProcess;

  auto pub = node.Advertise<KafkaMsg>("/cmd/arm", qos);
  ASSERT_TRUE(pub.valid());

  // Debug monitor attaches as kBestEffort on a kRejectNew topic.
  umx::SubscribeOptions dbg_opts{};
  dbg_opts.delivery = umx::DeliveryMode::kBestEffort;
  auto dbg = node.Subscribe<KafkaMsg>("/cmd/arm", qos, dbg_opts);
  ASSERT_TRUE(dbg.valid());
  EXPECT_FALSE(dbg.is_strict());

  // Publish 4 commands before real handler joins.
  for (uint32_t i = 0; i < 4u; ++i) {
    EXPECT_EQ(pub.Publish(KafkaMsg{i, i}), UMX_OK);
  }
  EXPECT_EQ(pub.Publish(KafkaMsg{4u, 4u}), UMX_ERR_FULL);

  // Debug monitor peeks all 4 commands — must NOT advance RejectNew floor_seq!
  for (uint32_t i = 0; i < 4u; ++i) {
    KafkaMsg m{};
    ASSERT_EQ(dbg.TryTake(&m), UMX_OK);
    EXPECT_EQ(m.seq_val, i);
  }
  EXPECT_EQ(pub.Publish(KafkaMsg{4u, 4u}), UMX_ERR_FULL);

  // Real handler joins (kAuto -> kStrict on kRejectNew) and receives all 4 commands!
  auto handler = node.Subscribe<KafkaMsg>("/cmd/arm", qos);
  ASSERT_TRUE(handler.valid());
  EXPECT_TRUE(handler.is_strict());
  for (uint32_t i = 0; i < 4u; ++i) {
    KafkaMsg m{};
    ASSERT_EQ(handler.TryTake(&m), UMX_OK);
    EXPECT_EQ(m.seq_val, i);
  }

  // Now debug monitor stalls while handler keeps processing 10 more commands -> 0 stalls!
  for (uint32_t i = 4u; i < 14u; ++i) {
    ASSERT_EQ(pub.Publish(KafkaMsg{i, i}), UMX_OK);
    KafkaMsg m{};
    ASSERT_EQ(handler.TryTake(&m), UMX_OK);
    EXPECT_EQ(m.seq_val, i);
  }
  EXPECT_EQ(handler.dropped_count(), 0u);
}

TEST(UmxV02Step2Test, ZeroCopySameTopicMixedStrictAndBestEffort) {
  umx::NodeOptions nopts{};
  const std::string dom = UniqueDomain("mixed_zc");
  nopts.domain = dom.c_str();
  umx::Node node(nopts);

  umx::BytesTopicQos qos{};
  qos.queue_depth = 4u;
  qos.arena_bytes = 4096u;
  qos.max_subscribers = 6u;
  qos.overflow = umx::OverflowPolicy::kOverwriteOldest;
  qos.durability = umx::Durability::kVolatile;
  qos.scope = umx::Scope::kProcess;

  auto pub = node.AdvertiseBytes("/mixed/zc", qos);
  ASSERT_TRUE(pub.valid());

  umx::SubscribeOptions be_opts{};
  be_opts.delivery = umx::DeliveryMode::kBestEffort;
  be_opts.start_pos = umx::StartPosition::kFromCurrent;
  auto sub_be = node.SubscribeBytes("/mixed/zc", qos, 0u, be_opts);

  umx::SubscribeOptions strict_opts{};
  strict_opts.delivery = umx::DeliveryMode::kStrict;
  strict_opts.start_pos = umx::StartPosition::kFromCurrent;
  auto sub_strict = node.SubscribeBytes("/mixed/zc", qos, 0u, strict_opts);
  ASSERT_TRUE(sub_be.valid() && sub_strict.valid());

  for (uint32_t i = 0; i < 4u; ++i) {
    ASSERT_EQ(pub.Publish(&i, sizeof(i)), UMX_OK);
  }
  uint32_t overflow_val = 4u;
  EXPECT_EQ(pub.Publish(&overflow_val, sizeof(overflow_val)), UMX_ERR_FULL);

  // Strict reader consumes 0..15 while best-effort stalls completely.
  for (uint32_t i = 0; i < 16u; ++i) {
    umx::BytesView view;
    ASSERT_EQ(sub_strict.TryTakeView(&view), UMX_OK);
    ASSERT_EQ(view.size(), sizeof(uint32_t));
    uint32_t v = 0u;
    std::memcpy(&v, view.data(), sizeof(v));
    EXPECT_EQ(v, i);
    view.Release();
    if (i + 4u < 16u) {
      uint32_t next_v = i + 4u;
      ASSERT_EQ(pub.Publish(&next_v, sizeof(next_v)), UMX_OK);
    }
  }
  EXPECT_EQ(sub_strict.dropped_count(), 0u);

  // Best-effort wakes up and skips evicted frames without ever blocking pub.
  umx::BytesView be_view;
  ASSERT_EQ(sub_be.TryTakeView(&be_view), UMX_OK);
  EXPECT_GT(sub_be.dropped_count(), 0u);
  be_view.Release();

  // Closing strict reader unblocks unlimited overwrite publishing.
  sub_strict.Close();
  for (uint32_t i = 16u; i < 40u; ++i) {
    ASSERT_EQ(pub.Publish(&i, sizeof(i)), UMX_OK);
  }
}

// ============================================================================
// 3. RetentionPolicy::kAtLeastOneConsumed & StartPosition
// ============================================================================

TEST(UmxV02Step2Test, AtLeastOneConsumedInlineAndZeroCopy) {
  umx::NodeOptions nopts{};
  const std::string dom = UniqueDomain("at_least_one");
  nopts.domain = dom.c_str();
  umx::Node node(nopts);

  // --- InlineRing ---
  umx::TopicQos qos{};
  qos.queue_depth = 4u;
  qos.overflow = umx::OverflowPolicy::kOverwriteOldest;
  qos.durability = umx::Durability::kVolatile;
  qos.retention = umx::RetentionPolicy::kAtLeastOneConsumed;
  qos.scope = umx::Scope::kProcess;

  auto pub = node.Advertise<KafkaMsg>("/retain/inline", qos);
  ASSERT_TRUE(pub.valid());

  // 0 subscribers yet: 4 messages buffered, 5th returns UMX_ERR_FULL.
  for (uint32_t i = 0; i < 4u; ++i) {
    ASSERT_EQ(pub.Publish(KafkaMsg{i, i}), UMX_OK);
  }
  EXPECT_EQ(pub.Publish(KafkaMsg{4u, 4u}), UMX_ERR_FULL);

  // A kLatest reader jumping to seq 3 must NOT falsely mark 0,1,2 as consumed!
  {
    umx::SubscribeOptions latest_opts{};
    latest_opts.consume = umx::ConsumePolicy::kLatest;
    latest_opts.delivery = umx::DeliveryMode::kBestEffort;
    latest_opts.start_pos = umx::StartPosition::kFromLatest;
    auto sub_latest = node.Subscribe<KafkaMsg>("/retain/inline", qos, latest_opts);
    ASSERT_TRUE(sub_latest.valid());
    KafkaMsg m{};
    ASSERT_EQ(sub_latest.TryTake(&m), UMX_OK);
    EXPECT_EQ(m.seq_val, 3u);
    EXPECT_EQ(pub.Publish(KafkaMsg{4u, 4u}), UMX_ERR_FULL);
  }

  // Now a sequential kBestEffort reader joins with kAuto -> starts at consumed_seq (0)!
  auto sub = node.Subscribe<KafkaMsg>("/retain/inline", qos);
  ASSERT_TRUE(sub.valid());
  KafkaMsg m{};
  ASSERT_EQ(sub.TryTake(&m), UMX_OK);
  EXPECT_EQ(m.seq_val, 0u);
  // Consuming seq 0 freed 1 slot immediately!
  ASSERT_EQ(pub.Publish(KafkaMsg{4u, 4u}), UMX_OK);
  EXPECT_EQ(pub.Publish(KafkaMsg{5u, 5u}), UMX_ERR_FULL);

  // Consuming 1, 2 frees 1, 2 AND 3 (already marked consumed by sub_latest earlier!)
  ASSERT_EQ(sub.TryTake(&m), UMX_OK);
  EXPECT_EQ(m.seq_val, 1u);
  ASSERT_EQ(sub.TryTake(&m), UMX_OK);
  EXPECT_EQ(m.seq_val, 2u);
  // Now 0,1,2,3 are all consumed -> slots for 5, 6, 7 are ALL free!
  ASSERT_EQ(pub.Publish(KafkaMsg{5u, 5u}), UMX_OK);
  ASSERT_EQ(pub.Publish(KafkaMsg{6u, 6u}), UMX_OK);
  ASSERT_EQ(pub.Publish(KafkaMsg{7u, 7u}), UMX_OK);

  // --- ZeroCopyRing ---
  umx::BytesTopicQos bqos{};
  bqos.queue_depth = 4u;
  bqos.arena_bytes = 2048u;
  bqos.overflow = umx::OverflowPolicy::kOverwriteOldest;
  bqos.durability = umx::Durability::kVolatile;
  bqos.retention = umx::RetentionPolicy::kAtLeastOneConsumed;
  bqos.scope = umx::Scope::kProcess;

  auto bpub = node.AdvertiseBytes("/retain/zc", bqos);
  ASSERT_TRUE(bpub.valid());
  for (uint32_t i = 0; i < 4u; ++i) {
    ASSERT_EQ(bpub.Publish(&i, sizeof(i)), UMX_OK);
  }
  uint32_t v4 = 4u;
  EXPECT_EQ(bpub.Publish(&v4, sizeof(v4)), UMX_ERR_FULL);

  auto bsub = node.SubscribeBytes("/retain/zc", bqos);
  ASSERT_TRUE(bsub.valid());
  for (uint32_t i = 0; i < 4u; ++i) {
    umx::BytesView view;
    ASSERT_EQ(bsub.TryTakeView(&view), UMX_OK);
    uint32_t v = 999u;
    std::memcpy(&v, view.data(), sizeof(v));
    EXPECT_EQ(v, i);
  }
  // All 4 views released & consumed -> publishing 4..7 succeeds!
  for (uint32_t i = 4u; i < 8u; ++i) {
    ASSERT_EQ(bpub.Publish(&i, sizeof(i)), UMX_OK);
  }
}

TEST(UmxV02Step2Test, StartPositionFromEarliestLatestCurrent) {
  umx::NodeOptions nopts{};
  const std::string dom = UniqueDomain("start_pos");
  nopts.domain = dom.c_str();
  umx::Node node(nopts);

  umx::TopicQos qos{};
  qos.queue_depth = 4u;
  qos.overflow = umx::OverflowPolicy::kOverwriteOldest;
  qos.durability = umx::Durability::kVolatile;
  qos.scope = umx::Scope::kProcess;

  auto pub = node.Advertise<KafkaMsg>("/start/test", qos);
  for (uint32_t i = 0; i < 6u; ++i) {
    ASSERT_EQ(pub.Publish(KafkaMsg{i, i}), UMX_OK);
  }

  // Earliest retained (queue_depth=4 -> seq 2,3,4,5)
  umx::SubscribeOptions o_early{};
  o_early.start_pos = umx::StartPosition::kFromEarliest;
  auto s_early = node.Subscribe<KafkaMsg>("/start/test", qos, o_early);
  for (uint32_t expected = 2u; expected < 6u; ++expected) {
    KafkaMsg m{};
    ASSERT_EQ(s_early.TryTake(&m), UMX_OK);
    EXPECT_EQ(m.seq_val, expected);
  }

  // Latest (seq 5 only)
  umx::SubscribeOptions o_lat{};
  o_lat.start_pos = umx::StartPosition::kFromLatest;
  auto s_lat = node.Subscribe<KafkaMsg>("/start/test", qos, o_lat);
  KafkaMsg ml{};
  ASSERT_EQ(s_lat.TryTake(&ml), UMX_OK);
  EXPECT_EQ(ml.seq_val, 5u);
  EXPECT_EQ(s_lat.TryTake(&ml), UMX_ERR_EMPTY);

  // Current (empty until seq 6 is published)
  umx::SubscribeOptions o_cur{};
  o_cur.start_pos = umx::StartPosition::kFromCurrent;
  auto s_cur = node.Subscribe<KafkaMsg>("/start/test", qos, o_cur);
  EXPECT_EQ(s_cur.TryTake(&ml), UMX_ERR_EMPTY);
  ASSERT_EQ(pub.Publish(KafkaMsg{6u, 6u}), UMX_OK);
  ASSERT_EQ(s_cur.TryTake(&ml), UMX_OK);
  EXPECT_EQ(ml.seq_val, 6u);
}

// ============================================================================
// 4. Kafka-Style Competing Consumer Groups (InlineRing & ZeroCopyRing)
// ============================================================================

TEST(UmxV02Step2Test, InlineConsumerGroupsStrictCompetingAndIndependentBroadcast) {
  umx::NodeOptions nopts{};
  const std::string dom = UniqueDomain("kafka_inline");
  nopts.domain = dom.c_str();
  umx::Node node(nopts);

  umx::TopicQos qos{};
  qos.queue_depth = 32u;
  qos.overflow = umx::OverflowPolicy::kOverwriteOldest;
  qos.durability = umx::Durability::kVolatile;
  qos.scope = umx::Scope::kProcess;

  auto pub = node.Advertise<KafkaMsg>("/kafka/orders", qos);
  ASSERT_TRUE(pub.valid());

  // Group 100 (kStrict): 3 competing workers share work losslessly.
  umx::SubscribeOptions g1_opts{};
  g1_opts.delivery = umx::DeliveryMode::kStrict;
  g1_opts.start_pos = umx::StartPosition::kFromCurrent;
  g1_opts.group_id = 100u;

  auto w1 = node.Subscribe<KafkaMsg>("/kafka/orders", qos, g1_opts);
  auto w2 = node.Subscribe<KafkaMsg>("/kafka/orders", qos, g1_opts);
  auto w3 = node.Subscribe<KafkaMsg>("/kafka/orders", qos, g1_opts);
  ASSERT_TRUE(w1.valid() && w2.valid() && w3.valid());
  EXPECT_EQ(w1.group_id(), 100u);

  // Joining existing strict group 100 with kBestEffort must fail with QOS_MISMATCH.
  umx::SubscribeOptions bad_g1 = g1_opts;
  bad_g1.delivery = umx::DeliveryMode::kBestEffort;
  auto w_bad = node.Subscribe<KafkaMsg>("/kafka/orders", qos, bad_g1);
  EXPECT_FALSE(w_bad.valid());
  EXPECT_EQ(w_bad.error(), UMX_ERR_QOS_MISMATCH);

  // Group 200 (kStrict): independent group of 2 workers receives full stream too!
  umx::SubscribeOptions g2_opts = g1_opts;
  g2_opts.group_id = 200u;
  auto g2_w1 = node.Subscribe<KafkaMsg>("/kafka/orders", qos, g2_opts);
  auto g2_w2 = node.Subscribe<KafkaMsg>("/kafka/orders", qos, g2_opts);
  ASSERT_TRUE(g2_w1.valid() && g2_w2.valid());

  // Standalone kBestEffort observer (stalled) — never blocks Group 100 or 200!
  umx::SubscribeOptions obs_opts{};
  obs_opts.delivery = umx::DeliveryMode::kBestEffort;
  obs_opts.start_pos = umx::StartPosition::kFromCurrent;
  auto obs = node.Subscribe<KafkaMsg>("/kafka/orders", qos, obs_opts);
  ASSERT_TRUE(obs.valid());

  constexpr uint32_t kTotal = 2000u;
  std::atomic<bool> done{false};
  std::vector<uint32_t> g1_seen[3];
  std::vector<uint32_t> g2_seen[2];

  auto run_worker = [&](umx::Subscriber<KafkaMsg> *sub,
                        std::vector<uint32_t> *out) {
    KafkaMsg m{};
    uint32_t spin = 0u;
    for (;;) {
      const umx_err rc = sub->TryTake(&m);
      if (rc == UMX_OK) {
        out->push_back(m.seq_val);
        spin = 0u;
      } else if (done.load(std::memory_order_acquire) && !sub->HasData()) {
        break;
      } else {
        umx::pal::SpinBackoffStep(spin++);
      }
    }
  };

  std::thread t1(run_worker, &w1, &g1_seen[0]);
  std::thread t2(run_worker, &w2, &g1_seen[1]);
  std::thread t3(run_worker, &w3, &g1_seen[2]);
  std::thread t4(run_worker, &g2_w1, &g2_seen[0]);
  std::thread t5(run_worker, &g2_w2, &g2_seen[1]);

  for (uint32_t i = 0; i < kTotal; ++i) {
    uint32_t spin = 0u;
    while (pub.Publish(KafkaMsg{i, i ^ 0x55AAu}) == UMX_ERR_FULL) {
      umx::pal::SpinBackoffStep(spin++);
    }
  }
  done.store(true, std::memory_order_release);

  t1.join();
  t2.join();
  t3.join();
  t4.join();
  t5.join();

  // Verify Group 100 received EVERY message [0..kTotal-1] EXACTLY ONCE!
  std::vector<uint32_t> g1_counts(kTotal, 0u);
  size_t g1_sum = 0u;
  for (int k = 0; k < 3; ++k) {
    g1_sum += g1_seen[k].size();
    for (uint32_t v : g1_seen[k]) {
      ASSERT_LT(v, kTotal);
      ++g1_counts[v];
    }
  }
  EXPECT_EQ(g1_sum, kTotal);
  for (uint32_t i = 0; i < kTotal; ++i) {
    ASSERT_EQ(g1_counts[i], 1u) << "Group 100 count mismatch at seq " << i;
  }

  // Verify Group 200 ALSO independently received EVERY message [0..kTotal-1] EXACTLY ONCE!
  std::vector<uint32_t> g2_counts(kTotal, 0u);
  size_t g2_sum = 0u;
  for (int k = 0; k < 2; ++k) {
    g2_sum += g2_seen[k].size();
    for (uint32_t v : g2_seen[k]) {
      ASSERT_LT(v, kTotal);
      ++g2_counts[v];
    }
  }
  EXPECT_EQ(g2_sum, kTotal);
  for (uint32_t i = 0; i < kTotal; ++i) {
    ASSERT_EQ(g2_counts[i], 1u) << "Group 200 count mismatch at seq " << i;
  }

  // Observer dropped frames because it stalled, without ever stalling groups!
  KafkaMsg om{};
  ASSERT_EQ(obs.TryTake(&om), UMX_OK);
  EXPECT_GT(obs.dropped_count(), 0u);
}

TEST(UmxV02Step2Test, ZeroCopyConsumerGroupStrictCompetingWorkers) {
  umx::NodeOptions nopts{};
  const std::string dom = UniqueDomain("kafka_zc");
  nopts.domain = dom.c_str();
  umx::Node node(nopts);

  umx::BytesTopicQos qos{};
  qos.queue_depth = 16u;
  qos.arena_bytes = 16384u;
  qos.max_subscribers = 8u;
  qos.overflow = umx::OverflowPolicy::kOverwriteOldest;
  qos.durability = umx::Durability::kVolatile;
  qos.scope = umx::Scope::kProcess;

  auto pub = node.AdvertiseBytes("/kafka/blobs", qos);
  ASSERT_TRUE(pub.valid());

  umx::SubscribeOptions g_opts{};
  g_opts.delivery = umx::DeliveryMode::kStrict;
  g_opts.start_pos = umx::StartPosition::kFromCurrent;
  g_opts.group_id = 77u;

  auto w1 = node.SubscribeBytes("/kafka/blobs", qos, 0u, g_opts);
  auto w2 = node.SubscribeBytes("/kafka/blobs", qos, 0u, g_opts);
  auto w3 = node.SubscribeBytes("/kafka/blobs", qos, 0u, g_opts);
  ASSERT_TRUE(w1.valid() && w2.valid() && w3.valid());

  constexpr uint32_t kTotal = 800u;
  std::atomic<bool> done{false};
  std::vector<uint32_t> seen[3];

  auto run_worker = [&](umx::BytesSubscriber *sub, std::vector<uint32_t> *out) {
    uint32_t spin = 0u;
    for (;;) {
      umx::BytesView view;
      const umx_err rc = sub->TryTakeView(&view);
      if (rc == UMX_OK) {
        ASSERT_GE(view.size(), sizeof(uint32_t));
        uint32_t val = 0u;
        std::memcpy(&val, view.data(), sizeof(val));
        out->push_back(val);
        spin = 0u;
      } else if (done.load(std::memory_order_acquire) && !sub->HasData()) {
        break;
      } else {
        umx::pal::SpinBackoffStep(spin++);
      }
    }
  };

  std::thread t1(run_worker, &w1, &seen[0]);
  std::thread t2(run_worker, &w2, &seen[1]);
  std::thread t3(run_worker, &w3, &seen[2]);

  for (uint32_t i = 0; i < kTotal; ++i) {
    uint8_t buf[64]{};
    std::memcpy(buf, &i, sizeof(i));
    const uint32_t sz = 8u + (i % 48u);
    uint32_t spin = 0u;
    while (pub.Publish(buf, sz) == UMX_ERR_FULL) {
      umx::pal::SpinBackoffStep(spin++);
    }
  }
  done.store(true, std::memory_order_release);

  t1.join();
  t2.join();
  t3.join();

  std::vector<uint32_t> counts(kTotal, 0u);
  for (int k = 0; k < 3; ++k) {
    for (uint32_t v : seen[k]) {
      ASSERT_LT(v, kTotal);
      ++counts[v];
    }
  }
  for (uint32_t i = 0; i < kTotal; ++i) {
    ASSERT_EQ(counts[i], 1u) << "ZeroCopy group count mismatch at seq " << i;
  }
}

// ============================================================================
// 5. Crash Reclamation (ReclaimOwner) for Dead Strict Subscribers
// ============================================================================

TEST(UmxV02Step2Test, InlineStrictSubscriberCrashReclaimOwner) {
  umx::InlineRingConfig cfg{};
  cfg.type_hash = umx::TypeHash<KafkaMsg>();
  cfg.payload_size = sizeof(KafkaMsg);
  cfg.payload_align = alignof(KafkaMsg);
  cfg.queue_depth = 4u;
  cfg.overflow = umx::OverflowPolicy::kOverwriteOldest;
  cfg.durability = umx::Durability::kVolatile;
  cfg.scope = umx::Scope::kProcess;

  const size_t bytes = umx::InlineRing::RequiredBytes(cfg);
  umx::HeapRegion reg;
  ASSERT_EQ(reg.Allocate(bytes, 64u), UMX_OK);

  umx::InlineRing ring;
  ASSERT_EQ(ring.Init(reg.view(), cfg), UMX_OK);

  umx::InlineWriter pub;
  ASSERT_EQ(pub.Bind(ring, 1u), UMX_OK);

  // Bind a simulated remote-process kStrict reader (owner_id = 77777) that hangs.
  umx::InlineReader dead_sub;
  umx::SubscribeOptions opts{};
  opts.delivery = umx::DeliveryMode::kStrict;
  opts.start_pos = umx::StartPosition::kFromCurrent;
  opts.owner_id = 77777u;
  ASSERT_EQ(dead_sub.Bind(ring, opts), UMX_OK);

  for (uint32_t i = 0; i < 4u; ++i) {
    KafkaMsg m{i, i};
    ASSERT_EQ(pub.Publish(&m), UMX_OK);
  }
  KafkaMsg m4{4u, 4u};
  EXPECT_EQ(pub.Publish(&m4), UMX_ERR_FULL);

  // Simulate SIGKILL reclamation of owner 77777.
  EXPECT_EQ(ring.ReclaimOwner(77777u), 1u);
  EXPECT_EQ(ring.SubscriberCount(), 0u);

  // Publisher immediately unblocks and resumes!
  ASSERT_EQ(pub.Publish(&m4), UMX_OK);

  // Cleanly detach dead_sub (Close() must be idempotent after ReclaimOwner).
  dead_sub.Close();

#if UMX_ENABLE_SHM
  // On Scope::kMachine, a dead remote OS PID is auto-reclaimed transparently on
  // publish when the strict subscriber would otherwise stall the ring!
  cfg.scope = umx::Scope::kMachine;
  ASSERT_EQ(ring.Init(reg.view(), cfg), UMX_OK);
  ASSERT_EQ(pub.Bind(ring, 1u), UMX_OK);
  umx::InlineReader dead_remote;
  opts.owner_id = 4194300u;  // Non-existent PID => ESRCH
  ASSERT_EQ(dead_remote.Bind(ring, opts), UMX_OK);
  for (uint32_t i = 0; i < 4u; ++i) {
    KafkaMsg m{i, i};
    ASSERT_EQ(pub.Publish(&m), UMX_OK);
  }
  // 5th publish detects dead PID 4194300 via ESRCH, reclaims it, and succeeds!
  ASSERT_EQ(pub.Publish(&m4), UMX_OK);
  EXPECT_EQ(ring.SubscriberCount(), 0u);
  dead_remote.Close();
#endif
}

}  // namespace
