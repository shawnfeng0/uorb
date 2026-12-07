/**
 * @file scenario_05_raw_image_frames.cc
 * Scenario 5 (REQ-SCENARIO-05): Fixed-size large RAW image frames (Mode C FramePool).
 *
 * Demonstrates:
 *  - 720p NV12 (~1.38 MB) 64B-aligned zero-copy frames via `FrameTopic` / `FramePool`
 *  - 3 concurrent consumers: Fast Preview + Video Encoder + Slow AI Inference
 *  - Slow AI pinning a 1.38 MB frame for 10ms NEVER blocks publisher or fast consumers.
 */

#include <umx/node.h>
#include <umx/topic.h>
#include <umx_pal/pal.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <thread>

int main() {
  umx::NodeOptions opts{};
  opts.domain = "example_scen05_rawimg";
  umx::Node node(opts);
  if (!node) return 1;

  constexpr uint32_t kFrameBytes = 1280u * 720u * 3u / 2u;  // 1,382,400 B
  constexpr uint32_t kTotalFrames = 30u;

  umx::FrameTopicQos qos{};
  qos.frame_bytes = kFrameBytes;
  qos.slot_count = 6u;  // >= 3 readers + 2 (pigeonhole non-blocking)
  qos.payload_align = 64u;
  qos.max_subscribers = 4u;
  qos.durability = umx::Durability::kTransientLocal;
  qos.scope = umx::Scope::kProcess;

  umx::FrameTopic cam("/example/camera/nv12_720p", qos);
  auto pub = node.AdvertiseFrames(cam);
  auto sub_preview = node.SubscribeFrames(cam, umx::ConsumePolicy::kLatest);
  auto sub_encoder = node.SubscribeFrames(cam, umx::ConsumePolicy::kSequential);
  auto sub_ai = node.SubscribeFrames(cam, umx::ConsumePolicy::kLatest);
  if (!pub || !sub_preview || !sub_encoder || !sub_ai) return 1;

  std::atomic<bool> stop{false};
  std::atomic<uint32_t> ready{0};
  std::atomic<uint32_t> c_prev{0}, c_enc{0}, c_ai{0}, c_err{0};

  auto verify = [&](const umx::FrameView &v) {
    if (v.size() != kFrameBytes ||
        (reinterpret_cast<uintptr_t>(v.data()) % 64u) != 0u) {
      c_err.fetch_add(1u);
      return;
    }
    uint32_t fid = 0u;
    std::memcpy(&fid, v.bytes(), sizeof(fid));
    if (v.bytes()[kFrameBytes - 1u] != static_cast<uint8_t>(fid & 0xFFu)) {
      c_err.fetch_add(1u);
    }
  };

  std::thread t_prev([&] {
    ready.fetch_add(1u, std::memory_order_release);
    while (!stop.load(std::memory_order_acquire) || sub_preview.HasData()) {
      umx::FrameView v;
      if (sub_preview.TryTakeView(&v) == UMX_OK) {
        verify(v);
        c_prev.fetch_add(1u);
      } else {
        sub_preview.WaitForData(1'000'000LL);
      }
    }
  });
  std::thread t_enc([&] {
    ready.fetch_add(1u, std::memory_order_release);
    while (!stop.load(std::memory_order_acquire) || sub_encoder.HasData()) {
      umx::FrameView v;
      if (sub_encoder.TryTakeView(&v) == UMX_OK) {
        verify(v);
        c_enc.fetch_add(1u);
      } else {
        sub_encoder.WaitForData(1'000'000LL);
      }
    }
  });
  std::thread t_ai([&] {
    ready.fetch_add(1u, std::memory_order_release);
    while (!stop.load(std::memory_order_acquire) || sub_ai.HasData()) {
      umx::FrameView v;
      if (sub_ai.TryTakeView(&v) == UMX_OK) {
        // Hold 1.38 MB frame pinned for 10ms without blocking camera/preview!
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        verify(v);
        c_ai.fetch_add(1u);
      } else {
        sub_ai.WaitForData(1'000'000LL);
      }
    }
  });

  while (ready.load(std::memory_order_acquire) < 3u) umx::pal::ThreadYield();

  uint32_t busy = 0u;
  for (uint32_t f = 1u; f <= kTotalFrames; ++f) {
    auto loan = pub.LoanFrame();
    if (!loan) {
      ++busy;
      continue;
    }
    std::memcpy(loan.bytes(), &f, sizeof(f));
    loan.bytes()[kFrameBytes - 1u] = static_cast<uint8_t>(f & 0xFFu);
    loan.SendFull(umx::pal::MonotonicTimeNs());
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }

  stop.store(true, std::memory_order_release);
  t_prev.join();
  t_enc.join();
  t_ai.join();

  std::printf(
      "[Scenario 05] 720p NV12 (%u B, 64B-aligned) published=%u (busy=%u) | "
      "preview=%u, encoder=%u, slow_ai=%u, errors=%u\n",
      kFrameBytes, kTotalFrames, busy, c_prev.load(), c_enc.load(), c_ai.load(),
      c_err.load());
  return (busy == 0u && c_err.load() == 0u && c_prev.load() > 0u &&
          c_enc.load() > 0u && c_ai.load() > 0u)
             ? 0
             : 2;
}
