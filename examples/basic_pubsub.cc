/**
 * @file basic_pubsub.cc
 * Demonstrates UMX v0.1 core ergonomics:
 *   1. Compile-time Topic<T> & TopicGroup<T> contracts (zero codegen)
 *   2. Zero-copy Loan<T> publishing
 *   3. Three-in-one zero-thread EventLoop (OnData + OnDataWithDeadline + AddPeriodic)
 *   4. One-line L3+ umx::Publish / umx::Read convenience facade
 */

#include <umx/easy.h>
#include <umx/event_loop.h>
#include <umx/node.h>
#include <umx/topic.h>

#include <cstdio>
#include <cstring>

struct ImuSample {
  static constexpr uint32_t kSchemaVersion = 1u;
  uint32_t seq;
  float gyro_rad_s[3];
  float accel_m_s2[3];
};
UMX_ASSERT_WIRE_POD(ImuSample, 28);

static constexpr umx::TopicQos kProcessQos = {
    8u,
    umx::OverflowPolicy::kOverwriteOldest,
    umx::Durability::kTransientLocal,
    umx::Scope::kProcess,
    umx::Encoding::kRawPod,
};

static constexpr umx::TopicGroup<ImuSample> kImuGroup("/sensor/imu", kProcessQos);
static constexpr umx::Topic<ImuSample> kQuickTopic("/demo/quick_imu", kProcessQos);

int main() {
  // ---- Part 1: Explicit Node + TopicGroup + EventLoop (Zero Background Threads) ----
  umx::NodeOptions opts{};
  opts.domain = "example_basic";
  opts.source_id = 1u;
  umx::Node node(opts);
  if (!node) {
    std::printf("Node init failed: %s\n", umx_strerror(node.error()));
    return 1;
  }

  auto pub0 = node.Advertise(kImuGroup[0]);
  auto sub0 = node.Subscribe(kImuGroup[0]);
  if (!pub0 || !sub0) {
    return 1;
  }

  umx::EventLoop loop;
  int received = 0;
  int ticks = 0;

  loop.OnDataWithDeadline(
      sub0, 100ULL * umx::pal::kNsPerMs,
      [&](const ImuSample &s, const umx::SampleMeta &meta) {
        ++received;
        std::printf("[OnData] seq=%u az=%.2f source=%u stamp=%llu\n", s.seq,
                    static_cast<double>(s.accel_m_s2[2]), meta.source_id,
                    static_cast<unsigned long long>(meta.stamp_ns));
      },
      []() { std::printf("[Watchdog] IMU stream timed out!\n"); });

  loop.AddPeriodic(10ULL * umx::pal::kNsPerMs, [&]() {
    ++ticks;
    auto loan = pub0.LoanSample();
    if (loan) {
      loan->seq = static_cast<uint32_t>(ticks);
      loan->gyro_rad_s[0] = 0.01f * static_cast<float>(ticks);
      loan->accel_m_s2[2] = 9.81f;
      (void)loan.Send();
    }
    if (ticks >= 3) {
      loop.Stop();
    }
  });

  (void)loop.Run();
  std::printf("EventLoop finished cleanly: ticks=%d received=%d\n", ticks,
              received);

  // ---- Part 2: L3+ Lazy One-Line Publish / Read ----
  umx::easy::Configure(opts);
  (void)umx::Publish(kQuickTopic, ImuSample{42u, {0, 0, 0}, {0, 0, 9.81f}});
  ImuSample snap{};
  if (umx::Read(kQuickTopic, &snap) == UMX_OK) {
    std::printf("[EasyRead] seq=%u az=%.2f\n", snap.seq,
                static_cast<double>(snap.accel_m_s2[2]));
  }
  umx::easy::Shutdown();
  return 0;
}
