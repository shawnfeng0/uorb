/**
 * @file scenario_03_mic_audio_fanout.cc
 * Scenario 3 (REQ-SCENARIO-03): 5-thread concurrent MIC audio fan-out.
 *
 * Single MIC PCM stream fanned out zero-copy to 5 independent consumer threads:
 *   1. Denoise (fast real-time DSP)
 *   2. Record (sequential audio recorder)
 *   3. Translate (slow high-latency ASR/translation)
 *   4. Call (low-latency VoIP, kLatest)
 *   5. Debug (randomly stalls, closes & re-attaches without affecting others)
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
  opts.domain = "example_scen03_mic";
  umx::Node node(opts);
  if (!node) return 1;

  constexpr uint32_t kPcmBytes = 640u;  // 20ms @ 16kHz 16-bit mono
  constexpr uint32_t kFrames = 60u;

  umx::BytesTopicQos qos{};
  qos.arena_bytes = 128u * 1024u;
  qos.queue_depth = 32u;
  qos.max_subscribers = 8u;
  qos.overflow = umx::OverflowPolicy::kOverwriteOldest;
  qos.scope = umx::Scope::kProcess;

  umx::BytesTopic mic("/example/audio/mic", qos);
  auto pub = node.AdvertiseBytes(mic);
  auto sub_denoise = node.SubscribeBytes(mic, umx::ConsumePolicy::kSequential);
  auto sub_record = node.SubscribeBytes(mic, umx::ConsumePolicy::kSequential);
  auto sub_translate = node.SubscribeBytes(mic, umx::ConsumePolicy::kSequential);
  auto sub_call = node.SubscribeBytes(mic, umx::ConsumePolicy::kLatest);
  auto sub_debug = node.SubscribeBytes(mic, umx::ConsumePolicy::kSequential);
  if (!pub || !sub_denoise || !sub_record || !sub_translate || !sub_call ||
      !sub_debug) {
    return 1;
  }

  std::atomic<bool> stop{false};
  std::atomic<uint32_t> ready{0};
  std::atomic<uint32_t> c_denoise{0}, c_record{0}, c_translate{0}, c_call{0},
      c_debug{0};

  auto fast_loop = [&](umx::BytesSubscriber &s, std::atomic<uint32_t> &cnt) {
    ready.fetch_add(1u, std::memory_order_release);
    while (!stop.load(std::memory_order_acquire) || s.HasData()) {
      umx::BytesView v;
      if (s.TryTakeView(&v) == UMX_OK) {
        cnt.fetch_add(1u, std::memory_order_relaxed);
      } else {
        s.WaitForData(2'000'000LL);
      }
    }
  };

  std::thread t1(fast_loop, std::ref(sub_denoise), std::ref(c_denoise));
  std::thread t2(fast_loop, std::ref(sub_record), std::ref(c_record));
  std::thread t3([&] {
    ready.fetch_add(1u, std::memory_order_release);
    while (!stop.load(std::memory_order_acquire)) {
      umx::BytesView v;
      if (sub_translate.TryTakeView(&v) == UMX_OK) {
        c_translate.fetch_add(1u, std::memory_order_relaxed);
        std::this_thread::sleep_for(std::chrono::milliseconds(4));
      } else {
        sub_translate.WaitForData(2'000'000LL);
      }
    }
  });
  std::thread t4(fast_loop, std::ref(sub_call), std::ref(c_call));
  std::thread t5([&] {
    ready.fetch_add(1u, std::memory_order_release);
    bool stalled_once = false;
    while (!stop.load(std::memory_order_acquire)) {
      umx::BytesView v;
      if (sub_debug.TryTakeView(&v) == UMX_OK) {
        const uint32_t n = c_debug.fetch_add(1u, std::memory_order_relaxed) + 1u;
        if (!stalled_once && n == 3u) {
          v.Release();
          std::this_thread::sleep_for(std::chrono::milliseconds(15));
          sub_debug.Close();
          sub_debug = node.SubscribeBytes(mic, umx::ConsumePolicy::kLatest);
          stalled_once = true;
        }
      } else {
        sub_debug.WaitForData(2'000'000LL);
      }
    }
  });

  while (ready.load(std::memory_order_acquire) < 5u) umx::pal::ThreadYield();

  for (uint32_t f = 1u; f <= kFrames; ++f) {
    auto loan = pub.LoanBytes(kPcmBytes);
    if (!loan) return 2;
    std::memset(loan.bytes(), static_cast<int>(f & 0xFFu), kPcmBytes);
    loan.Send(kPcmBytes, umx::pal::MonotonicTimeNs());
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }

  stop.store(true, std::memory_order_release);
  t1.join();
  t2.join();
  t3.join();
  t4.join();
  t5.join();

  std::printf(
      "[Scenario 03] MIC published=%u | denoise=%u, record=%u, call=%u, "
      "translate(slow)=%u, debug(restarted)=%u\n",
      kFrames, c_denoise.load(), c_record.load(), c_call.load(),
      c_translate.load(), c_debug.load());
  return (c_denoise.load() > 0u && c_record.load() > 0u && c_call.load() > 0u &&
          c_translate.load() > 0u && c_debug.load() > 0u)
             ? 0
             : 3;
}
