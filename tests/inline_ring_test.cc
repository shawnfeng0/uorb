#include <umx/inline_ring.h>
#include <umx/region.h>

#include <gtest/gtest.h>

#include <atomic>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

#if UMX_ENABLE_SHM
#include <csignal>
#include <sys/wait.h>
#include <unistd.h>
#endif

namespace {

struct alignas(8) ImuSample {
  uint32_t writer_id;
  uint32_t index;
  int64_t accel[3];
  uint32_t checksum;
};
UMX_ASSERT_WIRE_POD(ImuSample, 40);

uint32_t ComputeImuChecksum(const ImuSample &s) {
  uint32_t h = 2166136261u;
  auto mix = [&](uint32_t v) {
    h ^= v;
    h *= 16777619u;
  };
  mix(s.writer_id);
  mix(s.index);
  for (int i = 0; i < 3; ++i) {
    const auto u = static_cast<uint64_t>(s.accel[i]);
    mix(static_cast<uint32_t>(u));
    mix(static_cast<uint32_t>(u >> 32u));
  }
  return h ^ 0xA5A55A5Au;
}

ImuSample MakeImu(uint32_t writer_id, uint32_t index) {
  ImuSample s{};
  s.writer_id = writer_id;
  s.index = index;
  s.accel[0] = static_cast<int64_t>(index) * 101 - 7;
  s.accel[1] = static_cast<int64_t>(writer_id) * 99991 + index;
  s.accel[2] = -(static_cast<int64_t>(index) * 31337);
  s.checksum = ComputeImuChecksum(s);
  return s;
}

// Odd-sized 19-byte packed struct to verify tail-byte atomic copy without overruns.
struct OddPacket {
  uint8_t bytes[18];
  uint8_t xor_tag;
};
static_assert(sizeof(OddPacket) == 19, "OddPacket must be 19 bytes");

OddPacket MakeOddPacket(uint8_t seed) {
  OddPacket p{};
  uint8_t tag = 0x5Cu;
  for (size_t i = 0; i < sizeof(p.bytes); ++i) {
    p.bytes[i] = static_cast<uint8_t>(seed * 13u + i * 7u + 1u);
    tag ^= p.bytes[i];
  }
  p.xor_tag = tag;
  return p;
}

bool VerifyOddPacket(const OddPacket &p) {
  uint8_t tag = 0x5Cu;
  for (size_t i = 0; i < sizeof(p.bytes); ++i) {
    tag ^= p.bytes[i];
  }
  return p.xor_tag == tag;
}

}  // namespace

TEST(UmxInlineRingTest, ContractAndZeroTrustBoundsValidation) {
  umx::InlineRingConfig bad{};
  EXPECT_EQ(umx::InlineRing::RequiredBytes(bad), 0u);  // payload_size == 0

  bad.payload_size = sizeof(ImuSample);
  bad.payload_align = 3;  // not power of 2
  EXPECT_EQ(umx::InlineRing::RequiredBytes(bad), 0u);

  bad.payload_align = 8;
  bad.queue_depth = 0;
  EXPECT_EQ(umx::InlineRing::RequiredBytes(bad), 0u);

  bad.queue_depth = 131072;  // > 65536
  EXPECT_EQ(umx::InlineRing::RequiredBytes(bad), 0u);

  umx::InlineRingConfig cfg{};
  cfg.type_hash = 0x12345678u;
  cfg.payload_size = sizeof(ImuSample);
  cfg.payload_align = alignof(ImuSample);
  cfg.queue_depth = 4;

  const size_t req = umx::InlineRing::RequiredBytes(cfg);
  ASSERT_GT(req, 256u);

  umx::HeapRegion mem;
  ASSERT_EQ(mem.Allocate(req + 64, 64), UMX_OK);

  umx::InlineRing ring;
  // Unaligned base must fail.
  EXPECT_EQ(ring.Init(umx::RegionView{mem.data() + 1, req}, cfg),
            UMX_ERR_INVALID);
  // Undersized region must fail with UMX_ERR_NO_MEM.
  EXPECT_EQ(ring.Init(umx::RegionView{mem.data(), req - 1}, cfg),
            UMX_ERR_NO_MEM);
  // Valid Init succeeds.
  ASSERT_EQ(ring.Init(umx::RegionView{mem.data(), req}, cfg), UMX_OK);
  EXPECT_EQ(ring.Epoch(), 1u);

  // Wildcard queue_depth == 0 attaches cleanly.
  umx::InlineRing attached;
  umx::InlineRingConfig wildcard = cfg;
  wildcard.queue_depth = 0;
  EXPECT_EQ(attached.Attach(umx::RegionView{mem.data(), req}, wildcard), UMX_OK);

  // Type hash / size / align mismatch rejected.
  umx::InlineRingConfig wrong_type = cfg;
  wrong_type.type_hash = 0xDEADBEEFu;
  EXPECT_EQ(attached.Attach(umx::RegionView{mem.data(), req}, wrong_type),
            UMX_ERR_TYPE_MISMATCH);

  wrong_type = cfg;
  wrong_type.payload_size = 32;
  EXPECT_EQ(attached.Attach(umx::RegionView{mem.data(), req}, wrong_type),
            UMX_ERR_TYPE_MISMATCH);

  // QoS mismatch rejected.
  umx::InlineRingConfig wrong_qos = cfg;
  wrong_qos.overflow = umx::OverflowPolicy::kRejectNew;
  EXPECT_EQ(attached.Attach(umx::RegionView{mem.data(), req}, wrong_qos),
            UMX_ERR_QOS_MISMATCH);

  // Protocol version mismatch rejected.
  auto *mut_contract =
      reinterpret_cast<umx::ChannelContractHeader *>(mem.data());
  mut_contract->protocol_version = 99u;
  EXPECT_EQ(attached.Attach(umx::RegionView{mem.data(), req}, cfg),
            UMX_ERR_VERSION_MISMATCH);
  mut_contract->protocol_version = umx::kChannelProtocolVersion;

  // Corrupted geometry / offset bounds rejected (zero-trust SHM defense).
  const uint32_t saved_stride = mut_contract->slot_stride;
  mut_contract->slot_stride = 1024u * 1024u;
  EXPECT_EQ(attached.Attach(umx::RegionView{mem.data(), req}, cfg),
            UMX_ERR_CORRUPTED);
  mut_contract->slot_stride = saved_stride;

  mut_contract->queue_depth = 3u;  // Non-power-of-two
  EXPECT_EQ(attached.Attach(umx::RegionView{mem.data(), req}, cfg),
            UMX_ERR_CORRUPTED);
}

TEST(UmxInlineRingTest, OverwriteOldestSequentialAndLatestPolicies) {
  umx::InlineRingConfig cfg{};
  cfg.type_hash = 0xABCDEF01u;
  cfg.payload_size = sizeof(ImuSample);
  cfg.payload_align = alignof(ImuSample);
  cfg.queue_depth = 4;
  cfg.overflow = umx::OverflowPolicy::kOverwriteOldest;
  cfg.durability = umx::Durability::kVolatile;

  umx::HeapRegion mem;
  ASSERT_EQ(mem.Allocate(umx::InlineRing::RequiredBytes(cfg), 64), UMX_OK);

  umx::InlineRing ring;
  ASSERT_EQ(ring.Init(mem.view(), cfg), UMX_OK);
  EXPECT_EQ(ring.contract()->physical_slots, 8u);

  umx::InlineWriter writer;
  umx::InlineReader seq_reader;
  umx::InlineReader latest_reader;
  ASSERT_EQ(writer.Bind(ring, /*source_id=*/42u), UMX_OK);
  ASSERT_EQ(seq_reader.Bind(ring, umx::ConsumePolicy::kSequential), UMX_OK);
  ASSERT_EQ(latest_reader.Bind(ring, umx::ConsumePolicy::kLatest), UMX_OK);
  EXPECT_EQ(ring.PublisherCount(), 1u);
  EXPECT_EQ(writer.SubscriberCount(), 2u);

  EXPECT_FALSE(seq_reader.HasData());
  EXPECT_FALSE(latest_reader.HasData());

  // Publish 10 samples (0..9) into a depth-4 ring -> 0..5 overwritten, 6..9 retained.
  for (uint32_t i = 0; i < 10; ++i) {
    const ImuSample s = MakeImu(1u, i);
    ASSERT_EQ(writer.Publish(&s, /*stamp_ns=*/1000ULL + i,
                             i == 9 ? UMX_FLAG_KEYFRAME : UMX_FLAG_NONE),
              UMX_OK);
  }

  ASSERT_TRUE(seq_reader.HasData());
  for (uint32_t expected = 6; expected < 10; ++expected) {
    ImuSample out{};
    umx::SampleMeta meta{};
    ASSERT_EQ(seq_reader.TryTake(&out, &meta), UMX_OK);
    EXPECT_EQ(out.index, expected);
    EXPECT_EQ(out.checksum, ComputeImuChecksum(out));
    EXPECT_EQ(meta.seq, expected);
    EXPECT_EQ(meta.epoch, 1u);
    EXPECT_EQ(meta.stamp_ns, 1000ULL + expected);
    EXPECT_EQ(meta.source_id, 42u);
    EXPECT_EQ(meta.payload_len, sizeof(ImuSample));
    EXPECT_EQ(meta.flags, expected == 9 ? UMX_FLAG_KEYFRAME : UMX_FLAG_NONE);
  }
  EXPECT_EQ(seq_reader.dropped_count(), 6u);
  EXPECT_FALSE(seq_reader.HasData());
  ImuSample dummy{};
  EXPECT_EQ(seq_reader.TryTake(&dummy), UMX_ERR_EMPTY);

  // Latest reader jumps directly to sample 9 and counts 9 skipped samples.
  ASSERT_TRUE(latest_reader.HasData());
  ImuSample latest_out{};
  umx::SampleMeta latest_meta{};
  ASSERT_EQ(latest_reader.TryTake(&latest_out, &latest_meta), UMX_OK);
  EXPECT_EQ(latest_out.index, 9u);
  EXPECT_EQ(latest_meta.seq, 9u);
  EXPECT_EQ(latest_reader.dropped_count(), 9u);
  EXPECT_FALSE(latest_reader.HasData());
  EXPECT_EQ(latest_reader.TryTake(&dummy), UMX_ERR_EMPTY);
}

TEST(UmxInlineRingTest, TransientLocalVsVolatileDurability) {
  for (int dur_idx = 0; dur_idx < 2; ++dur_idx) {
    const bool is_tl = (dur_idx == 0);
    umx::InlineRingConfig cfg{};
    cfg.payload_size = sizeof(ImuSample);
    cfg.payload_align = alignof(ImuSample);
    cfg.queue_depth = 4;
    cfg.durability =
        is_tl ? umx::Durability::kTransientLocal : umx::Durability::kVolatile;

    umx::HeapRegion mem;
    ASSERT_EQ(mem.Allocate(umx::InlineRing::RequiredBytes(cfg), 64), UMX_OK);
    umx::InlineRing ring;
    ASSERT_EQ(ring.Init(mem.view(), cfg), UMX_OK);

    umx::InlineWriter writer;
    ASSERT_EQ(writer.Bind(ring), UMX_OK);
    for (uint32_t i = 0; i < 3; ++i) {
      const ImuSample s = MakeImu(7u, i);
      ASSERT_EQ(writer.Publish(&s), UMX_OK);
    }

    // Bind BOTH kSequential and kLatest AFTER 3 samples were already published.
    umx::InlineReader sub_seq;
    umx::InlineReader sub_lat;
    ASSERT_EQ(sub_seq.Bind(ring, umx::ConsumePolicy::kSequential), UMX_OK);
    ASSERT_EQ(sub_lat.Bind(ring, umx::ConsumePolicy::kLatest), UMX_OK);

    ImuSample out{};
    if (is_tl) {
      EXPECT_TRUE(sub_seq.HasData());
      EXPECT_TRUE(sub_lat.HasData());
      ASSERT_EQ(sub_seq.TryTake(&out), UMX_OK);
      EXPECT_EQ(out.index, 2u);
      ASSERT_EQ(sub_lat.TryTake(&out), UMX_OK);
      EXPECT_EQ(out.index, 2u);
    } else {
      EXPECT_FALSE(sub_seq.HasData());
      EXPECT_FALSE(sub_lat.HasData());
      EXPECT_EQ(sub_seq.TryTake(&out), UMX_ERR_EMPTY);
      EXPECT_EQ(sub_lat.TryTake(&out), UMX_ERR_EMPTY);
    }

    // Publishing sample 3 delivers it to both readers regardless of durability.
    const ImuSample s3 = MakeImu(7u, 3u);
    ASSERT_EQ(writer.Publish(&s3), UMX_OK);
    ASSERT_EQ(sub_seq.TryTake(&out), UMX_OK);
    EXPECT_EQ(out.index, 3u);
    ASSERT_EQ(sub_lat.TryTake(&out), UMX_OK);
    EXPECT_EQ(out.index, 3u);
  }
}

TEST(UmxInlineRingTest, RejectNewBackpressureAndMultiSubscriberSlowestGate) {
  umx::InlineRingConfig cfg{};
  cfg.payload_size = sizeof(ImuSample);
  cfg.payload_align = alignof(ImuSample);
  cfg.queue_depth = 4;
  cfg.overflow = umx::OverflowPolicy::kRejectNew;
  cfg.durability = umx::Durability::kTransientLocal;

  umx::HeapRegion mem;
  ASSERT_EQ(mem.Allocate(umx::InlineRing::RequiredBytes(cfg), 64), UMX_OK);
  umx::InlineRing ring;
  ASSERT_EQ(ring.Init(mem.view(), cfg), UMX_OK);

  umx::InlineWriter writer;
  ASSERT_EQ(writer.Bind(ring), UMX_OK);

  // 1) With 0 subscribers, writer fills queue_depth (4) then gets UMX_ERR_FULL.
  for (uint32_t i = 0; i < 4; ++i) {
    const ImuSample s = MakeImu(1u, i);
    ASSERT_EQ(writer.Publish(&s), UMX_OK);
  }
  const ImuSample extra = MakeImu(1u, 99u);
  EXPECT_EQ(writer.Publish(&extra), UMX_ERR_FULL);

  // 2) Late joiner binds and drains all 4 buffered items (0..3).
  umx::InlineReader slow_sub;
  ASSERT_EQ(slow_sub.Bind(ring), UMX_OK);
  for (uint32_t i = 0; i < 4; ++i) {
    ImuSample out{};
    ASSERT_EQ(slow_sub.TryTake(&out), UMX_OK);
    EXPECT_EQ(out.index, i);
  }

  // 3) Fast subscriber joins alongside slow subscriber.
  umx::InlineReader fast_sub;
  ASSERT_EQ(fast_sub.Bind(ring, umx::ConsumePolicy::kSequential), UMX_OK);
  // Note: fast_sub bound when all prior items were read, so TransientLocal gives it
  // latest_seq (3). Drain that historical sample so both cursors sit at seq 4.
  {
    ImuSample hist{};
    ASSERT_EQ(fast_sub.TryTake(&hist), UMX_OK);
    EXPECT_EQ(hist.index, 3u);
  }

  for (uint32_t i = 4; i < 8; ++i) {
    const ImuSample s = MakeImu(1u, i);
    ASSERT_EQ(writer.Publish(&s), UMX_OK);
  }
  // Fast subscriber drains all 4 (cursor -> 8), slow subscriber reads only 1 (cursor -> 5).
  for (uint32_t i = 4; i < 8; ++i) {
    ImuSample out{};
    ASSERT_EQ(fast_sub.TryTake(&out), UMX_OK);
    EXPECT_EQ(out.index, i);
  }
  {
    ImuSample out{};
    ASSERT_EQ(slow_sub.TryTake(&out), UMX_OK);
    EXPECT_EQ(out.index, 4u);
  }

  // Slowest cursor is 5, so seq 8 succeeds (lag = 3 < 4), then seq 9 hits UMX_ERR_FULL!
  const ImuSample s8 = MakeImu(1u, 8u);
  const ImuSample s9 = MakeImu(1u, 9u);
  EXPECT_EQ(writer.Publish(&s8), UMX_OK);
  EXPECT_EQ(writer.Publish(&s9), UMX_ERR_FULL);

  // Closing slow_sub immediately unblocks writer!
  slow_sub.Close();
  EXPECT_EQ(writer.Publish(&s9), UMX_OK);

  // Verify max RejectNew subscriber slot cap (8 total; fast_sub holds 1).
  umx::InlineReader extras[umx::kMaxRejectNewSubscribers];
  for (size_t i = 0; i < umx::kMaxRejectNewSubscribers - 1; ++i) {
    ASSERT_EQ(extras[i].Bind(ring), UMX_OK);
  }
  EXPECT_EQ(extras[umx::kMaxRejectNewSubscribers - 1].Bind(ring), UMX_ERR_BUSY);
  extras[0].Close();
  EXPECT_EQ(extras[umx::kMaxRejectNewSubscribers - 1].Bind(ring), UMX_OK);
}

TEST(UmxInlineRingTest, ZeroCopyLoanSendRaiiDiscardAndOddPayload) {
  umx::InlineRingConfig cfg{};
  cfg.payload_size = sizeof(OddPacket);
  cfg.payload_align = 1;
  cfg.queue_depth = 4;
  cfg.durability = umx::Durability::kVolatile;

  umx::HeapRegion mem;
  ASSERT_EQ(mem.Allocate(umx::InlineRing::RequiredBytes(cfg), 64), UMX_OK);
  umx::InlineRing ring;
  ASSERT_EQ(ring.Init(mem.view(), cfg), UMX_OK);

  umx::InlineWriter writer;
  umx::InlineReader reader;
  ASSERT_EQ(writer.Bind(ring, 9u), UMX_OK);
  ASSERT_EQ(reader.Bind(ring), UMX_OK);

  // Scope exit without Send() auto-discards slot 0 without counting as dropped.
  {
    umx::InlineLoan aborted;
    ASSERT_EQ(writer.Loan(&aborted), UMX_OK);
    ASSERT_TRUE(aborted.valid());
    EXPECT_EQ(aborted.capacity(), sizeof(OddPacket));
    EXPECT_FALSE(reader.HasData());
  }
  EXPECT_FALSE(reader.HasData());
  OddPacket out{};
  EXPECT_EQ(reader.TryTake(&out), UMX_ERR_EMPTY);
  EXPECT_EQ(reader.dropped_count(), 0u);

  // Move-constructed Loan + Send() commits slot 1 cleanly.
  {
    umx::InlineLoan l1;
    ASSERT_EQ(writer.Loan(&l1), UMX_OK);
    *static_cast<OddPacket *>(l1.data()) = MakeOddPacket(77u);
    umx::InlineLoan l2(std::move(l1));
    EXPECT_FALSE(l1.valid());
    ASSERT_TRUE(l2.valid());
    ASSERT_EQ(l2.Send(/*stamp_ns=*/55555ULL, UMX_FLAG_EOS), UMX_OK);
    EXPECT_FALSE(l2.valid());
  }

  EXPECT_TRUE(reader.HasData());
  umx::SampleMeta meta{};
  ASSERT_EQ(reader.TryTake(&out, &meta), UMX_OK);
  EXPECT_TRUE(VerifyOddPacket(out));
  EXPECT_EQ(meta.seq, 1u);
  EXPECT_EQ(meta.stamp_ns, 55555ULL);
  EXPECT_EQ(meta.flags, UMX_FLAG_EOS);
  EXPECT_EQ(reader.dropped_count(), 0u);
}

TEST(UmxInlineRingTest, MultiThreadMpmcOverwriteTearFreeAndDropAccounting) {
  umx::InlineRingConfig cfg{};
  cfg.payload_size = sizeof(ImuSample);
  cfg.payload_align = alignof(ImuSample);
  cfg.queue_depth = 16;
  cfg.overflow = umx::OverflowPolicy::kOverwriteOldest;
  cfg.durability = umx::Durability::kVolatile;

  umx::HeapRegion mem;
  ASSERT_EQ(mem.Allocate(umx::InlineRing::RequiredBytes(cfg), 64), UMX_OK);
  umx::InlineRing ring;
  ASSERT_EQ(ring.Init(mem.view(), cfg), UMX_OK);

  constexpr uint32_t kNumWriters = 4;
  constexpr uint32_t kMsgsPerWriter = 3000;
  constexpr uint32_t kTotalMsgs = kNumWriters * kMsgsPerWriter;

  umx::InlineReader seq_r1, seq_r2, lat_r;
  ASSERT_EQ(seq_r1.Bind(ring, umx::ConsumePolicy::kSequential), UMX_OK);
  ASSERT_EQ(seq_r2.Bind(ring, umx::ConsumePolicy::kSequential), UMX_OK);
  ASSERT_EQ(lat_r.Bind(ring, umx::ConsumePolicy::kLatest), UMX_OK);

  std::atomic<bool> writers_done{false};
  std::atomic<uint32_t> corrupt_count{0};
  uint64_t r1_taken = 0;
  uint64_t r2_taken = 0;
  uint64_t lat_taken = 0;

  auto run_seq_reader = [&](umx::InlineReader *r, uint64_t *taken_out) {
    ImuSample s{};
    for (;;) {
      while (r->TryTake(&s) == UMX_OK) {
        if (ComputeImuChecksum(s) != s.checksum) {
          corrupt_count.fetch_add(1u, std::memory_order_relaxed);
        }
        ++(*taken_out);
      }
      if (writers_done.load(std::memory_order_acquire)) {
        while (r->TryTake(&s) == UMX_OK) {
          if (ComputeImuChecksum(s) != s.checksum) {
            corrupt_count.fetch_add(1u, std::memory_order_relaxed);
          }
          ++(*taken_out);
        }
        break;
      }
      umx::pal::ThreadYield();
    }
  };

  std::thread t_r1(run_seq_reader, &seq_r1, &r1_taken);
  std::thread t_r2(run_seq_reader, &seq_r2, &r2_taken);
  std::thread t_lat([&] {
    ImuSample s{};
    while (!writers_done.load(std::memory_order_acquire)) {
      if (lat_r.TryTake(&s) == UMX_OK) {
        if (ComputeImuChecksum(s) != s.checksum) {
          corrupt_count.fetch_add(1u, std::memory_order_relaxed);
        }
        ++lat_taken;
      } else {
        umx::pal::ThreadYield();
      }
    }
    if (lat_r.TryTake(&s) == UMX_OK) {
      if (ComputeImuChecksum(s) != s.checksum) {
        corrupt_count.fetch_add(1u, std::memory_order_relaxed);
      }
      ++lat_taken;
    }
  });

  std::vector<std::thread> writers;
  for (uint32_t w = 0; w < kNumWriters; ++w) {
    writers.emplace_back([&, w] {
      umx::InlineWriter pub;
      ASSERT_EQ(pub.Bind(ring, w), UMX_OK);
      for (uint32_t i = 0; i < kMsgsPerWriter; ++i) {
        const ImuSample s = MakeImu(w, i);
        ASSERT_EQ(pub.Publish(&s), UMX_OK);
      }
    });
  }

  for (auto &wt : writers) wt.join();
  writers_done.store(true, std::memory_order_release);
  t_r1.join();
  t_r2.join();
  t_lat.join();

  EXPECT_EQ(corrupt_count.load(), 0u);
  EXPECT_GT(r1_taken, 0u);
  EXPECT_GT(r2_taken, 0u);
  EXPECT_EQ(r1_taken + seq_r1.dropped_count(), kTotalMsgs);
  EXPECT_EQ(r2_taken + seq_r2.dropped_count(), kTotalMsgs);
  EXPECT_GT(lat_taken + lat_r.dropped_count(), 0u);
}

TEST(UmxInlineRingTest, MultiThreadMpmcRejectNewIsLossless) {
  umx::InlineRingConfig cfg{};
  cfg.payload_size = sizeof(ImuSample);
  cfg.payload_align = alignof(ImuSample);
  cfg.queue_depth = 32;
  cfg.overflow = umx::OverflowPolicy::kRejectNew;
  cfg.durability = umx::Durability::kVolatile;

  umx::HeapRegion mem;
  ASSERT_EQ(mem.Allocate(umx::InlineRing::RequiredBytes(cfg), 64), UMX_OK);
  umx::InlineRing ring;
  ASSERT_EQ(ring.Init(mem.view(), cfg), UMX_OK);

  constexpr uint32_t kNumWriters = 3;
  constexpr uint32_t kMsgsPerWriter = 1500;
  constexpr uint32_t kTotalMsgs = kNumWriters * kMsgsPerWriter;

  umx::InlineReader r1, r2;
  ASSERT_EQ(r1.Bind(ring), UMX_OK);
  ASSERT_EQ(r2.Bind(ring), UMX_OK);

  std::atomic<uint32_t> corrupt{0};
  uint64_t r1_cnt = 0;
  uint64_t r2_cnt = 0;

  auto consume_exact = [&](umx::InlineReader *r, uint64_t *cnt) {
    ImuSample s{};
    while (*cnt < kTotalMsgs) {
      if (r->TryTake(&s) == UMX_OK) {
        if (ComputeImuChecksum(s) != s.checksum) {
          corrupt.fetch_add(1u, std::memory_order_relaxed);
        }
        ++(*cnt);
      } else {
        umx::pal::ThreadYield();
      }
    }
  };

  std::thread tr1(consume_exact, &r1, &r1_cnt);
  std::thread tr2(consume_exact, &r2, &r2_cnt);

  std::vector<std::thread> writers;
  for (uint32_t w = 0; w < kNumWriters; ++w) {
    writers.emplace_back([&, w] {
      umx::InlineWriter pub;
      ASSERT_EQ(pub.Bind(ring, w), UMX_OK);
      for (uint32_t i = 0; i < kMsgsPerWriter; ++i) {
        const ImuSample s = MakeImu(w, i);
        for (;;) {
          const umx_err err = pub.Publish(&s);
          if (err == UMX_OK) break;
          ASSERT_TRUE(err == UMX_ERR_FULL || err == UMX_ERR_BUSY);
          umx::pal::ThreadYield();
        }
      }
    });
  }

  for (auto &wt : writers) wt.join();
  tr1.join();
  tr2.join();

  EXPECT_EQ(corrupt.load(), 0u);
  EXPECT_EQ(r1_cnt, kTotalMsgs);
  EXPECT_EQ(r2_cnt, kTotalMsgs);
  EXPECT_EQ(r1.dropped_count(), 0u);
  EXPECT_EQ(r2.dropped_count(), 0u);
}

#if UMX_ENABLE_SHM
namespace {

std::string MakeRingDomain(const char *tag) {
  char buf[48];
  std::snprintf(buf, sizeof(buf), "ir_%s_%d", tag, static_cast<int>(::getpid()));
  return buf;
}

umx_err InitShmInlineRing(void *addr, size_t size, bool was_abandoned, void *ctx) {
  const auto *cfg = static_cast<const umx::InlineRingConfig *>(ctx);
  umx::InlineRing r;
  return r.Init(umx::RegionView{static_cast<uint8_t *>(addr), size}, *cfg,
                was_abandoned);
}

umx_err VerifyShmInlineRing(const void *addr, size_t size, void *ctx) {
  const auto *cfg = static_cast<const umx::InlineRingConfig *>(ctx);
  umx::InlineRing r;
  return r.Attach(
      umx::RegionView{const_cast<uint8_t *>(static_cast<const uint8_t *>(addr)),
                      size},
      *cfg);
}

}  // namespace

TEST(UmxInlineRingShmTest, SigkillMidLoanSkipAndAbandonedEpochReconnect) {
  const std::string domain = MakeRingDomain("crash");
  umx::ShmOpenOptions opts{};
  opts.domain = domain.c_str();
  (void)umx::ShmRegion::UnlinkTopic("/flight/attitude", opts);

  umx::InlineRingConfig cfg{};
  cfg.type_hash = 0x77889900u;
  cfg.payload_size = sizeof(ImuSample);
  cfg.payload_align = alignof(ImuSample);
  cfg.queue_depth = 4;
  cfg.overflow = umx::OverflowPolicy::kOverwriteOldest;
  cfg.durability = umx::Durability::kTransientLocal;
  const size_t shm_bytes = umx::InlineRing::RequiredBytes(cfg);

  // Part 1: Fork a publisher that publishes seq 0, claims Loan on seq 1, and gets SIGKILLed.
  int pfd[2]{-1, -1};
  ASSERT_EQ(::pipe(pfd), 0);

  const pid_t dead_pub = ::fork();
  ASSERT_GE(dead_pub, 0);
  if (dead_pub == 0) {
    ::close(pfd[0]);
    umx::ShmRegion shm;
    if (shm.OpenOrCreate("/flight/attitude", shm_bytes, opts, &InitShmInlineRing,
                         &VerifyShmInlineRing, &cfg) != UMX_OK) {
      ::_exit(1);
    }
    umx::InlineRing r;
    if (r.Attach(shm.view(), cfg) != UMX_OK) ::_exit(2);
    umx::InlineWriter w;
    if (w.Bind(r, 11u) != UMX_OK) ::_exit(3);

    const ImuSample s0 = MakeImu(11u, 100u);
    if (w.Publish(&s0) != UMX_OK) ::_exit(4);

    // Claim zero-copy loan on seq 1 and freeze until SIGKILL arrives!
    umx::InlineLoan stuck_loan;
    if (w.Loan(&stuck_loan) != UMX_OK) ::_exit(5);
    char tok = 'L';
    (void)::write(pfd[1], &tok, 1);
    for (;;) {
      ::pause();
    }
  }
  ::close(pfd[1]);
  char ready_tok = 0;
  ASSERT_EQ(::read(pfd[0], &ready_tok, 1), 1);
  ::close(pfd[0]);

  // Attach parent reader & backup writer BEFORE killing dead_pub so SHM stays live.
  {
    umx::ShmRegion parent_shm;
    ASSERT_EQ(parent_shm.OpenOrCreate("/flight/attitude", shm_bytes, opts,
                                      &InitShmInlineRing, &VerifyShmInlineRing,
                                      &cfg),
              UMX_OK);
    umx::InlineRing ring;
    ASSERT_EQ(ring.Attach(parent_shm.view(), cfg), UMX_OK);
    EXPECT_EQ(ring.Epoch(), 1u);

    umx::InlineReader reader;
    ASSERT_EQ(reader.Bind(ring, umx::ConsumePolicy::kSequential), UMX_OK);

    // Read seq 0 (published via TransientLocal before loan stalled at seq 1).
    ImuSample out{};
    ASSERT_EQ(reader.TryTake(&out), UMX_OK);
    EXPECT_EQ(out.index, 100u);

    // Kill dead_pub mid-loan on seq 1!
    ASSERT_EQ(::kill(dead_pub, SIGKILL), 0);
    int st = 0;
    ASSERT_EQ(::waitpid(dead_pub, &st, 0), dead_pub);

    // Backup writer publishes seq 2 behind stalled seq 1.
    umx::InlineWriter backup_w;
    ASSERT_EQ(backup_w.Bind(ring, 22u), UMX_OK);
    const ImuSample s2 = MakeImu(22u, 202u);
    ASSERT_EQ(backup_w.Publish(&s2), UMX_OK);

    // Wait past the 50ms SIGKILL writer stall grace window, then verify reader
    // skips dead seq 1 (dropped_count == 1) and delivers seq 2 cleanly!
    ::usleep(60000);
    umx::SampleMeta meta{};
    ASSERT_EQ(reader.TryTake(&out, &meta), UMX_OK);
    EXPECT_EQ(out.index, 202u);
    EXPECT_EQ(meta.seq, 2u);
    EXPECT_EQ(reader.dropped_count(), 1u);
  }

  // Part 2: Now let a sole process hold SHM and die via SIGKILL -> abandoned takeover
  // increments epoch from 1 -> 2 and resets ring cleanly.
  int pfd2[2]{-1, -1};
  ASSERT_EQ(::pipe(pfd2), 0);
  const pid_t lone_owner = ::fork();
  ASSERT_GE(lone_owner, 0);
  if (lone_owner == 0) {
    ::close(pfd2[0]);
    umx::ShmRegion shm;
    if (shm.OpenOrCreate("/flight/attitude", shm_bytes, opts, &InitShmInlineRing,
                         &VerifyShmInlineRing, &cfg) != UMX_OK) {
      ::_exit(1);
    }
    char tok = 'A';
    (void)::write(pfd2[1], &tok, 1);
    for (;;) {
      ::pause();
    }
  }
  ::close(pfd2[1]);
  ASSERT_EQ(::read(pfd2[0], &ready_tok, 1), 1);
  ::close(pfd2[0]);
  ASSERT_EQ(::kill(lone_owner, SIGKILL), 0);
  int st2 = 0;
  ASSERT_EQ(::waitpid(lone_owner, &st2, 0), lone_owner);

  // Survivor opens abandoned SHM -> epoch increments (1 -> 2 -> 3 across two takeovers).
  {
    umx::ShmRegion survivor_shm;
    umx::ShmOpenOutcome out{};
    ASSERT_EQ(survivor_shm.OpenOrCreate("/flight/attitude", shm_bytes, opts,
                                        &InitShmInlineRing, &VerifyShmInlineRing,
                                        &cfg, &out),
              UMX_OK);
    EXPECT_TRUE(out.was_abandoned);

    umx::InlineRing ring;
    ASSERT_EQ(ring.Attach(survivor_shm.view(), cfg), UMX_OK);
    EXPECT_GE(ring.Epoch(), 2u);

    // Also verify live InlineReader auto-resyncs if epoch advances underneath it.
    umx::InlineReader reader;
    ASSERT_EQ(reader.Bind(ring), UMX_OK);
    const uint32_t old_epoch = ring.Epoch();

    ASSERT_EQ(ring.Init(survivor_shm.view(), cfg, /*was_abandoned=*/true), UMX_OK);
    EXPECT_EQ(ring.Epoch(), old_epoch + 1u);

    umx::InlineWriter writer;
    ASSERT_EQ(writer.Bind(ring, 33u), UMX_OK);
    const ImuSample fresh = MakeImu(33u, 777u);
    ASSERT_EQ(writer.Publish(&fresh), UMX_OK);

    ImuSample recv{};
    umx::SampleMeta meta{};
    ASSERT_EQ(reader.TryTake(&recv, &meta), UMX_OK);
    EXPECT_EQ(recv.index, 777u);
    EXPECT_EQ(meta.epoch, old_epoch + 1u);
    EXPECT_EQ(meta.seq, 0u);
  }

  EXPECT_EQ(umx::ShmRegion::UnlinkTopic("/flight/attitude", opts), UMX_OK);
}
#endif
