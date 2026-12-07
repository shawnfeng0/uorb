#include <gtest/gtest.h>

#include <atomic>
#include <cstdint>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

#if UMX_ENABLE_SHM
#include <sys/wait.h>
#include <unistd.h>
#endif

#include <umx/frame_pool.h>
#include <umx/node.h>
#include <umx/topic.h>
#include <umx_pal/pal.h>

namespace {

std::string UniqueFpDomain(const char *tag) {
  static std::atomic<uint32_t> counter{1};
  return std::string("umx_fp_") + tag + "_" +
         std::to_string(counter.fetch_add(1u));
}

TEST(UmxFramePoolTest, ZeroCopyAlignmentSlowAiPinningNeverStallsPublisher) {
  umx::NodeOptions nopts{};
  const std::string dom = UniqueFpDomain("slow_ai");
  nopts.domain = dom.c_str();
  umx::Node node(nopts);
  ASSERT_TRUE(node.valid());

  // 256 KB fixed raw image frame, 5 slots (Pigeonhole: 1 pinned AI + 1 latest + 1 writing <= 5).
  constexpr uint32_t kFrameBytes = 256u * 1024u;
  umx::FrameTopicQos qos{};
  qos.frame_bytes = kFrameBytes;
  qos.slot_count = 5u;
  qos.payload_align = 64u;
  qos.max_subscribers = 6u;
  qos.durability = umx::Durability::kTransientLocal;
  qos.scope = umx::Scope::kProcess;

  const umx::FrameTopic kRawCam("/camera/raw_nv12", qos, 0xCAFEF00Du);
  auto pub = node.AdvertiseFrames(kRawCam);
  auto sub_preview = node.SubscribeFrames(kRawCam, umx::ConsumePolicy::kSequential);
  auto sub_encoder = node.SubscribeFrames(kRawCam, umx::ConsumePolicy::kSequential);
  auto sub_ai = node.SubscribeFrames(kRawCam, umx::ConsumePolicy::kLatest);
  ASSERT_TRUE(pub.valid() && sub_preview.valid() && sub_encoder.valid() &&
              sub_ai.valid());

  // Publish frame 0 via zero-copy FrameLoan.
  {
    auto loan = pub.LoanFrame();
    ASSERT_TRUE(loan.valid());
    EXPECT_EQ(reinterpret_cast<uintptr_t>(loan.data()) & 63u, 0u);  // 64B aligned!
    EXPECT_EQ(loan.capacity(), kFrameBytes);
    std::memset(loan.bytes(), 0xA0, kFrameBytes);
    uint32_t frame_id = 0u;
    std::memcpy(loan.bytes(), &frame_id, sizeof(frame_id));
    ASSERT_EQ(loan.SendFull(1000ULL, UMX_FLAG_KEYFRAME), UMX_OK);
  }

  // All 3 readers grab frame 0: verify TRUE ZERO-COPY (exact same physical address!).
  umx::FrameView v_prev, v_enc, v_ai_pinned;
  ASSERT_EQ(sub_preview.TryTakeView(&v_prev), UMX_OK);
  ASSERT_EQ(sub_encoder.TryTakeView(&v_enc), UMX_OK);
  ASSERT_EQ(sub_ai.TryTakeView(&v_ai_pinned), UMX_OK);
  EXPECT_EQ(v_prev.data(), v_enc.data());
  EXPECT_EQ(v_prev.data(), v_ai_pinned.data());
  EXPECT_EQ(reinterpret_cast<uintptr_t>(v_ai_pinned.data()) & 63u, 0u);
  EXPECT_EQ(v_ai_pinned.size(), kFrameBytes);
  EXPECT_EQ(v_ai_pinned.meta().flags, UMX_FLAG_KEYFRAME);
  const uint32_t pinned_slot = v_ai_pinned.slot_index();

  // Preview and encoder release frame 0; Slow AI KEEPS v_ai_pinned held!
  v_prev.Release();
  v_enc.Release();

  // Camera publishes 50 more frames while Slow AI holds frame 0 pinned!
  for (uint32_t f = 1u; f <= 50u; ++f) {
    auto loan = pub.LoanFrame();
    ASSERT_TRUE(loan.valid()) << "Publisher stalled at frame " << f;
    // Must NEVER recycle Slow AI's pinned slot!
    EXPECT_NE(loan.slot_index(), pinned_slot);
    std::memset(loan.bytes(), static_cast<int>(f & 0xFFu), kFrameBytes);
    std::memcpy(loan.bytes(), &f, sizeof(f));
    ASSERT_EQ(loan.SendFull(1000ULL + f), UMX_OK);

    // Fast preview & fast encoder receive EVERY single frame zero-copy without stall!
    ASSERT_EQ(sub_preview.TryTakeView(&v_prev), UMX_OK);
    ASSERT_EQ(sub_encoder.TryTakeView(&v_enc), UMX_OK);
    EXPECT_EQ(v_prev.data(), v_enc.data());
    uint32_t got_id = 999u;
    std::memcpy(&got_id, v_prev.bytes(), sizeof(got_id));
    EXPECT_EQ(got_id, f);
    v_prev.Release();
    v_enc.Release();
  }
  EXPECT_EQ(sub_preview.dropped_count(), 0u);
  EXPECT_EQ(sub_encoder.dropped_count(), 0u);

  // Verify Slow AI's pinned frame 0 is STILL 100% intact and untouched!
  uint32_t ai_id = 999u;
  std::memcpy(&ai_id, v_ai_pinned.bytes(), sizeof(ai_id));
  EXPECT_EQ(ai_id, 0u);
  EXPECT_EQ(v_ai_pinned.bytes()[kFrameBytes - 1u], 0xA0u);

  // Slow AI finishes inference, releases frame 0, and jumps to latest frame (50)!
  v_ai_pinned.Release();
  umx::FrameView v_ai_next;
  ASSERT_EQ(sub_ai.TryTakeView(&v_ai_next), UMX_OK);
  std::memcpy(&ai_id, v_ai_next.bytes(), sizeof(ai_id));
  EXPECT_EQ(ai_id, 50u);
  EXPECT_EQ(sub_ai.dropped_count(), 49u);
  v_ai_next.Release();

  // Verify ListTopics reports ChannelMode::kFramePool accurately.
  bool found = false;
  ASSERT_EQ(node.ListTopics(
                "/camera",
                [](const umx::TopicInfo *info, void *ctx) -> bool {
                  if (std::strcmp(info->topic, "/camera/raw_nv12") == 0 &&
                      info->mode == umx::ChannelMode::kFramePool &&
                      info->payload_size == kFrameBytes) {
                    *static_cast<bool *>(ctx) = true;
                  }
                  return true;
                },
                &found),
            UMX_OK);
  EXPECT_TRUE(found);
}

TEST(UmxFramePoolTest, DiscardReclaimOwnerAndMultiThreadStress) {
  umx::FramePoolConfig cfg{};
  cfg.type_hash = 0x1234u;
  cfg.frame_bytes = 4096u;
  cfg.slot_count = 6u;
  cfg.payload_align = 64u;
  cfg.max_subscribers = 6u;
  cfg.durability = umx::Durability::kVolatile;
  cfg.scope = umx::Scope::kProcess;

  const size_t req = umx::FramePool::RequiredBytes(cfg);
  ASSERT_GT(req, 0u);
  umx::HeapRegion reg;
  ASSERT_EQ(reg.Allocate(req, 64u), UMX_OK);

  umx::FramePool pool;
  ASSERT_EQ(pool.Init(reg.view(), cfg), UMX_OK);

  umx::FramePoolWriter writer;
  ASSERT_EQ(writer.Bind(pool, 1u), UMX_OK);

  // Loan + Discard must not consume sequence numbers or leak slots.
  for (int i = 0; i < 20; ++i) {
    umx::FramePoolLoan loan;
    ASSERT_EQ(writer.LoanFrame(&loan), UMX_OK);
    loan.Discard();
  }

  // ReclaimOwner test: pin all 6 slots via a dead owner, verify BUSY then ReclaimOwner!
  umx::FramePoolReader dead_reader;
  ASSERT_EQ(dead_reader.Bind(pool, umx::ConsumePolicy::kSequential, 88888u),
            UMX_OK);
  umx::FramePoolView leaked[6];
  for (uint32_t i = 0; i < 6u; ++i) {
    umx::FramePoolLoan loan;
    ASSERT_EQ(writer.LoanFrame(&loan), UMX_OK);
    std::memset(loan.bytes(), static_cast<int>(i), 64u);
    ASSERT_EQ(loan.Send(64u), UMX_OK);
    ASSERT_EQ(dead_reader.TryTakeView(&leaked[i]), UMX_OK);
  }
  umx::FramePoolLoan blocked;
  EXPECT_EQ(writer.LoanFrame(&blocked), UMX_ERR_BUSY);

  // Reclaim owner 88888 -> immediately frees all 6 slots!
  EXPECT_EQ(pool.ReclaimOwner(88888u), 1u);
  ASSERT_EQ(writer.LoanFrame(&blocked), UMX_OK);
  blocked.Discard();
  // Releasing already-reclaimed views must be a safe no-op!
  for (auto &v : leaked) v.Release();
  dead_reader.Close();

  // Multi-thread concurrent stress: 1 publisher + 3 fast readers + 1 slow pinner.
  constexpr uint32_t kFrames = 200u;
  std::atomic<bool> stop{false};
  std::atomic<uint32_t> ready_threads{0};
  std::atomic<uint32_t> fast_reads[3]{{0}, {0}, {0}};
  std::atomic<uint32_t> slow_reads{0};

  umx::FramePoolReader r_fast[3];
  umx::FramePoolReader r_slow;
  for (int k = 0; k < 3; ++k) {
    ASSERT_EQ(r_fast[k].Bind(pool, umx::ConsumePolicy::kSequential), UMX_OK);
  }
  ASSERT_EQ(r_slow.Bind(pool, umx::ConsumePolicy::kLatest), UMX_OK);

  std::vector<std::thread> threads;
  for (int k = 0; k < 3; ++k) {
    threads.emplace_back([&, k] {
      ready_threads.fetch_add(1u, std::memory_order_release);
      while (!stop.load(std::memory_order_acquire) || r_fast[k].HasData()) {
        umx::FramePoolView v;
        if (r_fast[k].TryTakeView(&v) == UMX_OK) {
          ASSERT_EQ(v.size(), 4096u);
          uint32_t fid = 0u;
          std::memcpy(&fid, v.bytes(), sizeof(fid));
          EXPECT_EQ(v.bytes()[4095u], static_cast<uint8_t>(fid & 0xFFu));
          fast_reads[k].fetch_add(1u, std::memory_order_relaxed);
        } else {
          umx::pal::ThreadYield();
        }
      }
    });
  }
  threads.emplace_back([&] {
    ready_threads.fetch_add(1u, std::memory_order_release);
    while (!stop.load(std::memory_order_acquire) || r_slow.HasData()) {
      umx::FramePoolView v;
      if (r_slow.TryTakeView(&v) == UMX_OK) {
        uint32_t fid = 0u;
        std::memcpy(&fid, v.bytes(), sizeof(fid));
        // Hold frame pinned for 2 ms while publisher keeps running!
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
        EXPECT_EQ(v.bytes()[4095u], static_cast<uint8_t>(fid & 0xFFu));
        slow_reads.fetch_add(1u, std::memory_order_relaxed);
      } else {
        umx::pal::ThreadYield();
      }
    }
  });

  while (ready_threads.load(std::memory_order_acquire) < 4u) {
    umx::pal::ThreadYield();
  }

  for (uint32_t f = 1u; f <= kFrames; ++f) {
    umx::FramePoolLoan loan;
    uint32_t spin = 0u;
    while (writer.LoanFrame(&loan) == UMX_ERR_BUSY) {
      umx::pal::SpinBackoffStep(spin++);
    }
    std::memcpy(loan.bytes(), &f, sizeof(f));
    loan.bytes()[4095u] = static_cast<uint8_t>(f & 0xFFu);
    ASSERT_EQ(loan.SendFull(f), UMX_OK);
    if ((f % 40u) == 0u) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  }
  stop.store(true, std::memory_order_release);
  for (auto &t : threads) t.join();
  EXPECT_GT(fast_reads[0].load(), 0u);
  EXPECT_GT(slow_reads.load(), 0u);
}

#if UMX_ENABLE_SHM
TEST(UmxFramePoolTest, CrossProcessShmZeroCopyRawFrames) {
  const std::string dom = UniqueFpDomain("shm_raw");
  umx::NodeOptions nopts{};
  nopts.domain = dom.c_str();

  umx::FrameTopicQos qos{};
  qos.frame_bytes = 128u * 1024u;
  qos.slot_count = 4u;
  qos.payload_align = 64u;
  qos.durability = umx::Durability::kTransientLocal;
  qos.scope = umx::Scope::kMachine;

  umx::Node parent_node(nopts);
  ASSERT_TRUE(parent_node.valid());
  auto pub = parent_node.AdvertiseFrames("/shm/raw_img", qos);
  ASSERT_TRUE(pub.valid());

  {
    auto loan = pub.LoanFrame();
    ASSERT_TRUE(loan.valid());
    std::memset(loan.bytes(), 0x5Au, qos.frame_bytes);
    uint32_t magic = 0xDEADBEEFu;
    std::memcpy(loan.bytes(), &magic, sizeof(magic));
    ASSERT_EQ(loan.SendFull(4242ULL, UMX_FLAG_KEYFRAME), UMX_OK);
  }

  const pid_t pid = ::fork();
  ASSERT_GE(pid, 0);
  if (pid == 0) {
    umx::Node child_node(nopts);
    auto sub = child_node.SubscribeFrames("/shm/raw_img", qos);
    if (!sub.valid()) ::_exit(10);
    umx::FrameView view;
    if (sub.TakeView(&view, 2000LL * umx::pal::kNsPerMs) != UMX_OK) ::_exit(11);
    uint32_t magic = 0u;
    std::memcpy(&magic, view.bytes(), sizeof(magic));
    if (magic != 0xDEADBEEFu || view.size() != qos.frame_bytes ||
        view.bytes()[qos.frame_bytes - 1u] != 0x5Au ||
        (reinterpret_cast<uintptr_t>(view.data()) & 63u) != 0u) {
      ::_exit(12);
    }
    ::_exit(0);
  }

  int status = 0;
  ASSERT_EQ(::waitpid(pid, &status, 0), pid);
  EXPECT_TRUE(WIFEXITED(status));
  EXPECT_EQ(WEXITSTATUS(status), 0);

  pub.Close();
  (void)parent_node.UnlinkTopic("/shm/raw_img");
}
#endif

}  // namespace
