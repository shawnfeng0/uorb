#include <umx/region.h>
#include <umx/zero_copy_ring.h>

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

// Wire header placed at start of variable-length test frames to verify integrity.
struct VarFrameHeader {
  uint32_t writer_id;
  uint32_t frame_idx;
  uint32_t total_len;
  uint32_t fnv_hash;
};

uint32_t HashBytesFnv1a(const uint8_t *data, size_t len) {
  uint32_t h = 2166136261u;
  for (size_t i = 0; i < len; ++i) {
    h ^= data[i];
    h *= 16777619u;
  }
  return h;
}

void FillVarFrame(uint8_t *buf, uint32_t len, uint32_t writer_id,
                  uint32_t frame_idx) {
  ASSERT_GE(len, sizeof(VarFrameHeader));
  for (uint32_t i = sizeof(VarFrameHeader); i < len; ++i) {
    buf[i] = static_cast<uint8_t>((frame_idx * 31u + writer_id * 17u + i) & 0xFFu);
  }
  VarFrameHeader hdr{};
  hdr.writer_id = writer_id;
  hdr.frame_idx = frame_idx;
  hdr.total_len = len;
  hdr.fnv_hash = HashBytesFnv1a(buf + sizeof(VarFrameHeader),
                                len - sizeof(VarFrameHeader));
  std::memcpy(buf, &hdr, sizeof(hdr));
}

bool VerifyVarFrame(const uint8_t *buf, uint32_t len,
                    uint32_t *out_frame_idx = nullptr) {
  if (!buf || len < sizeof(VarFrameHeader)) {
    return false;
  }
  VarFrameHeader hdr{};
  std::memcpy(&hdr, buf, sizeof(hdr));
  if (hdr.total_len != len) {
    return false;
  }
  const uint32_t actual_hash = HashBytesFnv1a(buf + sizeof(VarFrameHeader),
                                              len - sizeof(VarFrameHeader));
  if (actual_hash != hdr.fnv_hash) {
    return false;
  }
  if (out_frame_idx) {
    *out_frame_idx = hdr.frame_idx;
  }
  return true;
}

}  // namespace

TEST(UmxZeroCopyRingTest, ContractAndZeroTrustDescriptorBoundsValidation) {
  umx::ZeroCopyRingConfig bad{};
  bad.payload_align = 7;  // Not power of 2
  EXPECT_EQ(umx::ZeroCopyRing::RequiredBytes(bad), 0u);

  bad = umx::ZeroCopyRingConfig{};
  bad.arena_bytes = 4096;
  bad.max_payload_size = 3000;  // Exceeds arena_bytes / 2
  EXPECT_EQ(umx::ZeroCopyRing::RequiredBytes(bad), 0u);

  bad = umx::ZeroCopyRingConfig{};
  bad.max_subscribers = 32;  // Exceeds kMaxZeroCopySubscribers (16)
  EXPECT_EQ(umx::ZeroCopyRing::RequiredBytes(bad), 0u);

  umx::ZeroCopyRingConfig cfg{};
  cfg.type_hash = 0xCAFE1234u;
  cfg.payload_align = 64;
  cfg.queue_depth = 8;
  cfg.arena_bytes = 8192;

  const size_t req = umx::ZeroCopyRing::RequiredBytes(cfg);
  ASSERT_GT(req, 8192u);

  umx::HeapRegion mem;
  ASSERT_EQ(mem.Allocate(req + 64, 64), UMX_OK);

  umx::ZeroCopyRing ring;
  EXPECT_EQ(ring.Init(umx::RegionView{mem.data() + 8, req}, cfg),
            UMX_ERR_INVALID);
  EXPECT_EQ(ring.Init(umx::RegionView{mem.data(), req - 1}, cfg),
            UMX_ERR_NO_MEM);
  ASSERT_EQ(ring.Init(umx::RegionView{mem.data(), req}, cfg), UMX_OK);

  // Wildcard attach succeeds; mismatched type / QoS / version fail cleanly.
  umx::ZeroCopyRing attached;
  umx::ZeroCopyRingConfig wild = cfg;
  wild.queue_depth = 0;
  EXPECT_EQ(attached.Attach(umx::RegionView{mem.data(), req}, wild), UMX_OK);

  umx::ZeroCopyRingConfig bad_type = cfg;
  bad_type.type_hash = 0x11111111u;
  EXPECT_EQ(attached.Attach(umx::RegionView{mem.data(), req}, bad_type),
            UMX_ERR_TYPE_MISMATCH);

  umx::ZeroCopyRingConfig bad_qos = cfg;
  bad_qos.overflow = umx::OverflowPolicy::kRejectNew;
  EXPECT_EQ(attached.Attach(umx::RegionView{mem.data(), req}, bad_qos),
            UMX_ERR_QOS_MISMATCH);

  // Publish one valid frame, then corrupt descriptor payload_offset in SHM to
  // verify reader's zero-trust bounds check returns UMX_ERR_CORRUPTED (no crash).
  umx::ZeroCopyWriter writer;
  umx::ZeroCopyReader reader;
  ASSERT_EQ(writer.Bind(ring, 1u), UMX_OK);
  ASSERT_EQ(reader.Bind(ring), UMX_OK);

  uint8_t msg[128]{};
  FillVarFrame(msg, sizeof(msg), 1u, 7u);
  ASSERT_EQ(writer.Publish(msg, sizeof(msg)), UMX_OK);

  // Corrupt slot 0 payload_offset (+12 bytes into descriptor 0 at ring_offset).
  auto *desc0_u32 =
      reinterpret_cast<uint32_t *>(mem.data() + ring.contract()->ring_offset);
  desc0_u32[3] = 999999u;  // Out-of-bounds offset!

  umx::SampleView view;
  EXPECT_EQ(reader.TryTakeView(&view), UMX_ERR_CORRUPTED);
  EXPECT_FALSE(view.valid());
}

TEST(UmxZeroCopyRingTest, VariableLengthZeroHolePackingAndShrinkOnSend) {
  // 8 KB arena with 64B alignment and RejectNew:
  // A fixed-block 2 KB pool could hold at most 4 items; here we reserve 2048 B
  // per loan (simulating unknown Protobuf/FlatBuffers upper bound) and commit
  // variable 40..280 B payloads -> Shrink-on-Send packs 24 items with zero holes!
  umx::ZeroCopyRingConfig cfg{};
  cfg.payload_align = 64;
  cfg.queue_depth = 32;
  cfg.arena_bytes = 8192;
  cfg.overflow = umx::OverflowPolicy::kRejectNew;
  cfg.durability = umx::Durability::kTransientLocal;

  umx::HeapRegion mem;
  ASSERT_EQ(mem.Allocate(umx::ZeroCopyRing::RequiredBytes(cfg), 64), UMX_OK);
  umx::ZeroCopyRing ring;
  ASSERT_EQ(ring.Init(mem.view(), cfg), UMX_OK);
  EXPECT_EQ(ring.FreeArenaBytes(), 8192u);

  umx::ZeroCopyWriter writer;
  umx::ZeroCopyReader reader;
  ASSERT_EQ(writer.Bind(ring, 77u), UMX_OK);
  ASSERT_EQ(reader.Bind(ring), UMX_OK);

  constexpr uint32_t kBatchCount = 24;
  for (uint32_t i = 0; i < kBatchCount; ++i) {
    const uint32_t actual_len = 32u + (i * 11u) % 220u;
    umx::ZeroCopyLoan loan;
    ASSERT_EQ(writer.LoanBytes(2048u, &loan), UMX_OK) << "failed at i=" << i;
    EXPECT_EQ(reinterpret_cast<uintptr_t>(loan.bytes()) & 63u, 0u);
    FillVarFrame(loan.bytes(), actual_len, 77u, i);
    ASSERT_EQ(loan.Send(actual_len, 10000ULL + i,
                        (i == 0) ? UMX_FLAG_KEYFRAME : UMX_FLAG_NONE),
              UMX_OK);
  }

  // Also test a 0-byte EOS marker frame.
  ASSERT_EQ(writer.Publish(nullptr, 0u, 99999ULL, UMX_FLAG_EOS), UMX_OK);

  for (uint32_t i = 0; i < kBatchCount; ++i) {
    umx::SampleView view;
    ASSERT_EQ(reader.TryTakeView(&view), UMX_OK);
    EXPECT_EQ(reinterpret_cast<uintptr_t>(view.bytes()) & 63u, 0u);
    uint32_t idx = 0;
    EXPECT_TRUE(VerifyVarFrame(view.bytes(), view.size(), &idx));
    EXPECT_EQ(idx, i);
    EXPECT_EQ(view.meta().stamp_ns, 10000ULL + i);
    EXPECT_EQ(view.meta().source_id, 77u);
  }

  umx::SampleView eos_view;
  ASSERT_EQ(reader.TryTakeView(&eos_view), UMX_OK);
  EXPECT_EQ(eos_view.size(), 0u);
  EXPECT_EQ(eos_view.meta().flags, UMX_FLAG_EOS);
  eos_view.Release();

  // After all SampleViews are released, 100% of the 8 KB arena is reclaimed!
  EXPECT_EQ(ring.FreeArenaBytes(), 8192u);
}

TEST(UmxZeroCopyRingTest, WrapAroundContiguityAcrossManyArenaLaps) {
  umx::ZeroCopyRingConfig cfg{};
  cfg.payload_align = 64;
  cfg.queue_depth = 8;
  cfg.arena_bytes = 8192;
  cfg.overflow = umx::OverflowPolicy::kRejectNew;

  umx::HeapRegion mem;
  ASSERT_EQ(mem.Allocate(umx::ZeroCopyRing::RequiredBytes(cfg), 64), UMX_OK);
  umx::ZeroCopyRing ring;
  ASSERT_EQ(ring.Init(mem.view(), cfg), UMX_OK);

  umx::ZeroCopyWriter writer;
  umx::ZeroCopyReader reader;
  ASSERT_EQ(writer.Bind(ring, 3u), UMX_OK);
  ASSERT_EQ(reader.Bind(ring), UMX_OK);

  // Stream 200 irregular frames (500 B .. 3900 B) across ~100 laps of the 8 KB arena.
  for (uint32_t i = 0; i < 200; ++i) {
    const uint32_t len = 500u + (i * 733u) % 3400u;
    umx::ZeroCopyLoan loan;
    ASSERT_EQ(writer.LoanBytes(len, &loan), UMX_OK);
    FillVarFrame(loan.bytes(), len, 3u, i);
    ASSERT_EQ(loan.Send(len), UMX_OK);

    umx::SampleView view;
    ASSERT_EQ(reader.TryTakeView(&view), UMX_OK);
    ASSERT_EQ(view.size(), len);
    uint32_t got_idx = 0;
    EXPECT_TRUE(VerifyVarFrame(view.bytes(), view.size(), &got_idx));
    EXPECT_EQ(got_idx, i);
  }
  EXPECT_EQ(ring.FreeArenaBytes(), 8192u);
}

TEST(UmxZeroCopyRingTest, OneWriterMultiReaderZeroCopyBroadcastAndPinSafety) {
  umx::ZeroCopyRingConfig cfg{};
  cfg.payload_align = 64;
  cfg.queue_depth = 8;
  cfg.arena_bytes = 16384;
  cfg.overflow = umx::OverflowPolicy::kOverwriteOldest;
  cfg.durability = umx::Durability::kTransientLocal;

  umx::HeapRegion mem;
  ASSERT_EQ(mem.Allocate(umx::ZeroCopyRing::RequiredBytes(cfg), 64), UMX_OK);
  umx::ZeroCopyRing ring;
  ASSERT_EQ(ring.Init(mem.view(), cfg), UMX_OK);

  umx::ZeroCopyWriter writer;
  umx::ZeroCopyReader r1, r2, r3;
  ASSERT_EQ(writer.Bind(ring, 5u), UMX_OK);
  ASSERT_EQ(r1.Bind(ring), UMX_OK);
  ASSERT_EQ(r2.Bind(ring), UMX_OK);
  ASSERT_EQ(r3.Bind(ring), UMX_OK);

  // Publish a 6 KB keyframe; all 3 readers inspect the EXACT same memory address!
  {
    umx::ZeroCopyLoan loan;
    ASSERT_EQ(writer.LoanBytes(6144u, &loan), UMX_OK);
    FillVarFrame(loan.bytes(), 6000u, 5u, 1u);
    ASSERT_EQ(loan.Send(6000u, 12345ULL, UMX_FLAG_KEYFRAME), UMX_OK);
  }

  umx::SampleView v1, v2, v3;
  ASSERT_EQ(r1.TryTakeView(&v1), UMX_OK);
  ASSERT_EQ(r2.TryTakeView(&v2), UMX_OK);
  ASSERT_EQ(r3.TryTakeView(&v3), UMX_OK);
  EXPECT_EQ(v1.bytes(), v2.bytes());
  EXPECT_EQ(v2.bytes(), v3.bytes());

  // Release v1 and v3, AND close r2 while v2 is STILL alive on stack!
  v1.Release();
  v3.Release();
  r2.Close();
  EXPECT_TRUE(v2.valid());

  // Publish another 6 KB frame (fits in remaining 10 KB of the 16 KB arena).
  std::vector<uint8_t> tmp(6000u);
  FillVarFrame(tmp.data(), 6000u, 5u, 2u);
  ASSERT_EQ(writer.Publish(tmp.data(), 6000u), UMX_OK);

  // Next 6 KB frame needs to wrap & evict frame #1, which is STILL pinned by v2!
  // Writer must refuse with UMX_ERR_BUSY instead of tearing v2's memory!
  FillVarFrame(tmp.data(), 6000u, 5u, 3u);
  EXPECT_EQ(writer.Publish(tmp.data(), 6000u), UMX_ERR_BUSY);
  uint32_t verify_idx = 0;
  EXPECT_TRUE(VerifyVarFrame(v2.bytes(), v2.size(), &verify_idx));
  EXPECT_EQ(verify_idx, 1u);

  // As soon as v2 releases, frame #1's bytes are reclaimed and writer succeeds!
  v2.Release();
  EXPECT_EQ(writer.Publish(tmp.data(), 6000u), UMX_OK);
}

TEST(UmxZeroCopyRingTest, OverwriteOldestByteEvictionAndRejectNewLeaseHold) {
  // Part A: OverwriteOldest evicts old frames when byte arena fills before queue_depth.
  {
    umx::ZeroCopyRingConfig cfg{};
    cfg.payload_align = 64;
    cfg.queue_depth = 16;   // 16 descriptors,
    cfg.arena_bytes = 4096; // ...but 4 KB arena holds at most four 1 KB frames!
    cfg.overflow = umx::OverflowPolicy::kOverwriteOldest;
    cfg.durability = umx::Durability::kVolatile;

    umx::HeapRegion mem;
    ASSERT_EQ(mem.Allocate(umx::ZeroCopyRing::RequiredBytes(cfg), 64), UMX_OK);
    umx::ZeroCopyRing ring;
    ASSERT_EQ(ring.Init(mem.view(), cfg), UMX_OK);

    umx::ZeroCopyWriter writer;
    umx::ZeroCopyReader seq_r, lat_r;
    ASSERT_EQ(writer.Bind(ring), UMX_OK);
    ASSERT_EQ(seq_r.Bind(ring, umx::ConsumePolicy::kSequential), UMX_OK);
    ASSERT_EQ(lat_r.Bind(ring, umx::ConsumePolicy::kLatest), UMX_OK);

    uint8_t buf[1024]{};
    for (uint32_t i = 0; i < 10; ++i) {
      FillVarFrame(buf, sizeof(buf), 1u, i);
      ASSERT_EQ(writer.Publish(buf, sizeof(buf)), UMX_OK);
    }

    uint64_t read_cnt = 0;
    umx::SampleView v;
    while (seq_r.TryTakeView(&v) == UMX_OK) {
      uint32_t idx = 0;
      EXPECT_TRUE(VerifyVarFrame(v.bytes(), v.size(), &idx));
      EXPECT_EQ(idx, 6u + read_cnt);
      ++read_cnt;
    }
    EXPECT_EQ(read_cnt, 4u);
    EXPECT_EQ(seq_r.dropped_count(), 6u);

    ASSERT_EQ(lat_r.TryTakeView(&v), UMX_OK);
    uint32_t lat_idx = 0;
    EXPECT_TRUE(VerifyVarFrame(v.bytes(), v.size(), &lat_idx));
    EXPECT_EQ(lat_idx, 9u);
    EXPECT_EQ(lat_r.dropped_count(), 9u);
  }

  // Part B: RejectNew holds arena bytes until SampleView is destroyed.
  {
    umx::ZeroCopyRingConfig cfg{};
    cfg.payload_align = 64;
    cfg.queue_depth = 8;
    cfg.arena_bytes = 4096;
    cfg.overflow = umx::OverflowPolicy::kRejectNew;

    umx::HeapRegion mem;
    ASSERT_EQ(mem.Allocate(umx::ZeroCopyRing::RequiredBytes(cfg), 64), UMX_OK);
    umx::ZeroCopyRing ring;
    ASSERT_EQ(ring.Init(mem.view(), cfg), UMX_OK);

    umx::ZeroCopyWriter writer;
    umx::ZeroCopyReader reader;
    ASSERT_EQ(writer.Bind(ring), UMX_OK);
    ASSERT_EQ(reader.Bind(ring), UMX_OK);

    uint8_t buf[2048]{};
    FillVarFrame(buf, sizeof(buf), 2u, 0u);
    ASSERT_EQ(writer.Publish(buf, sizeof(buf)), UMX_OK);
    FillVarFrame(buf, sizeof(buf), 2u, 1u);
    ASSERT_EQ(writer.Publish(buf, sizeof(buf)), UMX_OK);

    // Arena (4096 B) is now 100% full -> 3rd frame gets UMX_ERR_FULL.
    FillVarFrame(buf, sizeof(buf), 2u, 2u);
    EXPECT_EQ(writer.Publish(buf, sizeof(buf)), UMX_ERR_FULL);

    // Reader takes view on frame 0 without releasing yet -> STILL full!
    umx::SampleView held_view;
    ASSERT_EQ(reader.TryTakeView(&held_view), UMX_OK);
    EXPECT_EQ(writer.Publish(buf, sizeof(buf)), UMX_ERR_FULL);

    // Releasing held_view frees 2048 B immediately -> writer unblocks!
    held_view.Release();
    EXPECT_EQ(writer.Publish(buf, sizeof(buf)), UMX_OK);
  }
}

TEST(UmxZeroCopyRingTest, MultiThreadMpmcVariablePayloadLosslessStress) {
  umx::ZeroCopyRingConfig cfg{};
  cfg.payload_align = 32;
  cfg.queue_depth = 32;
  cfg.arena_bytes = 65536;
  cfg.overflow = umx::OverflowPolicy::kRejectNew;
  cfg.durability = umx::Durability::kVolatile;

  umx::HeapRegion mem;
  ASSERT_EQ(mem.Allocate(umx::ZeroCopyRing::RequiredBytes(cfg), 64), UMX_OK);
  umx::ZeroCopyRing ring;
  ASSERT_EQ(ring.Init(mem.view(), cfg), UMX_OK);

  constexpr uint32_t kWriters = 3;
  constexpr uint32_t kMsgsPerWriter = 1000;
  constexpr uint32_t kTotalMsgs = kWriters * kMsgsPerWriter;

  umx::ZeroCopyReader r1, r2;
  ASSERT_EQ(r1.Bind(ring), UMX_OK);
  ASSERT_EQ(r2.Bind(ring), UMX_OK);

  std::atomic<uint32_t> corrupt{0};
  uint64_t c1 = 0, c2 = 0;

  auto run_reader = [&](umx::ZeroCopyReader *r, uint64_t *cnt) {
    while (*cnt < kTotalMsgs) {
      umx::SampleView v;
      if (r->TryTakeView(&v) == UMX_OK) {
        if (!VerifyVarFrame(v.bytes(), v.size())) {
          corrupt.fetch_add(1u, std::memory_order_relaxed);
        }
        ++(*cnt);
      } else {
        umx::pal::ThreadYield();
      }
    }
  };

  std::thread tr1(run_reader, &r1, &c1);
  std::thread tr2(run_reader, &r2, &c2);

  std::vector<std::thread> writers;
  for (uint32_t w = 0; w < kWriters; ++w) {
    writers.emplace_back([&, w] {
      umx::ZeroCopyWriter pub;
      ASSERT_EQ(pub.Bind(ring, w), UMX_OK);
      uint8_t local[1024]{};
      for (uint32_t i = 0; i < kMsgsPerWriter; ++i) {
        const uint32_t len = 24u + ((i * 53u + w * 19u) % 900u);
        FillVarFrame(local, len, w, i);
        for (;;) {
          const umx_err err = pub.Publish(local, len);
          if (err == UMX_OK) break;
          ASSERT_EQ(err, UMX_ERR_FULL);
          umx::pal::ThreadYield();
        }
      }
    });
  }

  for (auto &wt : writers) wt.join();
  tr1.join();
  tr2.join();

  EXPECT_EQ(corrupt.load(), 0u);
  EXPECT_EQ(c1, kTotalMsgs);
  EXPECT_EQ(c2, kTotalMsgs);
  EXPECT_EQ(r1.dropped_count(), 0u);
  EXPECT_EQ(r2.dropped_count(), 0u);
  EXPECT_EQ(ring.FreeArenaBytes(), 65536u);
}

#if UMX_ENABLE_SHM
namespace {

std::string MakeZcDomain(const char *tag) {
  char buf[48];
  std::snprintf(buf, sizeof(buf), "zc_%s_%d", tag, static_cast<int>(::getpid()));
  return buf;
}

umx_err InitShmZcRing(void *addr, size_t size, bool was_abandoned, void *ctx) {
  const auto *cfg = static_cast<const umx::ZeroCopyRingConfig *>(ctx);
  umx::ZeroCopyRing r;
  return r.Init(umx::RegionView{static_cast<uint8_t *>(addr), size}, *cfg,
                was_abandoned);
}

umx_err VerifyShmZcRing(const void *addr, size_t size, void *ctx) {
  const auto *cfg = static_cast<const umx::ZeroCopyRingConfig *>(ctx);
  umx::ZeroCopyRing r;
  return r.Attach(
      umx::RegionView{const_cast<uint8_t *>(static_cast<const uint8_t *>(addr)),
                      size},
      *cfg);
}

}  // namespace

TEST(UmxZeroCopyRingShmTest, SigkillSubscriberHeldViewAutoReclamation) {
  const std::string domain = MakeZcDomain("held");
  umx::ShmOpenOptions opts{};
  opts.domain = domain.c_str();
  (void)umx::ShmRegion::UnlinkTopic("/camera/h264", opts);

  umx::ZeroCopyRingConfig cfg{};
  cfg.type_hash = 0x48323634u;
  cfg.payload_align = 64;
  cfg.queue_depth = 8;
  cfg.arena_bytes = 16384;  // 16 KB arena
  cfg.overflow = umx::OverflowPolicy::kOverwriteOldest;
  cfg.durability = umx::Durability::kTransientLocal;
  const size_t shm_bytes = umx::ZeroCopyRing::RequiredBytes(cfg);

  umx::ShmRegion pub_shm;
  ASSERT_EQ(pub_shm.OpenOrCreate("/camera/h264", shm_bytes, opts, &InitShmZcRing,
                                 &VerifyShmZcRing, &cfg),
            UMX_OK);
  umx::ZeroCopyRing ring;
  ASSERT_EQ(ring.Attach(pub_shm.view(), cfg), UMX_OK);

  umx::ZeroCopyWriter writer;
  ASSERT_EQ(writer.Bind(ring, 1u), UMX_OK);

  std::vector<uint8_t> frame(6000u);
  FillVarFrame(frame.data(), 6000u, 1u, 0u);
  ASSERT_EQ(writer.Publish(frame.data(), 6000u), UMX_OK);

  // Fork a subscriber that grabs a zero-copy SampleView on frame #0 (pinning 6 KB)
  // and freezes until SIGKILLed!
  int pfd[2]{-1, -1};
  ASSERT_EQ(::pipe(pfd), 0);

  const pid_t victim = ::fork();
  ASSERT_GE(victim, 0);
  if (victim == 0) {
    ::close(pfd[0]);
    umx::ShmRegion sub_shm;
    if (sub_shm.OpenOrCreate("/camera/h264", shm_bytes, opts, &InitShmZcRing,
                             &VerifyShmZcRing, &cfg) != UMX_OK) {
      ::_exit(1);
    }
    umx::ZeroCopyRing sub_ring;
    if (sub_ring.Attach(sub_shm.view(), cfg) != UMX_OK) ::_exit(2);
    umx::ZeroCopyReader sub;
    if (sub.Bind(sub_ring) != UMX_OK) ::_exit(3);

    umx::SampleView pinned_view;
    if (sub.TryTakeView(&pinned_view) != UMX_OK) ::_exit(4);
    char ready = 'P';
    (void)::write(pfd[1], &ready, 1);
    for (;;) {
      ::pause();
    }
  }
  ::close(pfd[1]);
  char tok = 0;
  ASSERT_EQ(::read(pfd[0], &tok, 1), 1);
  ::close(pfd[0]);
  EXPECT_EQ(ring.SubscriberCount(), 1u);

  // SIGKILL the subscriber while it holds pinned_view!
  ASSERT_EQ(::kill(victim, SIGKILL), 0);
  int st = 0;
  ASSERT_EQ(::waitpid(victim, &st, 0), victim);
  ASSERT_TRUE(WIFSIGNALED(st));

  // Stream ten 6 KB frames (60 KB across a 16 KB arena!). Writer must automatically
  // detect dead subscriber via HeldTable, reclaim the leaked SampleView refcount,
  // decrement SubscriberCount() to 0, and never wedge!
  for (uint32_t i = 1; i <= 10; ++i) {
    FillVarFrame(frame.data(), 6000u, 1u, i);
    ASSERT_EQ(writer.Publish(frame.data(), 6000u), UMX_OK) << "wedged at i=" << i;
  }
  EXPECT_EQ(ring.SubscriberCount(), 0u);

  // Attach a live reader, drain latest retained frames, and verify arena recovers!
  umx::ZeroCopyReader survivor;
  ASSERT_EQ(survivor.Bind(ring), UMX_OK);
  {
    umx::SampleView v;
    ASSERT_EQ(survivor.TryTakeView(&v), UMX_OK);
    uint32_t idx = 0;
    EXPECT_TRUE(VerifyVarFrame(v.bytes(), v.size(), &idx));
    EXPECT_EQ(idx, 10u);
  }

  survivor.Close();
  writer.Close();
  pub_shm.Close();
  EXPECT_EQ(umx::ShmRegion::UnlinkTopic("/camera/h264", opts), UMX_OK);
}
#endif
