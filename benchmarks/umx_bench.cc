/**
 * @file umx_bench.cc
 * UMX v0.1 Latency Micro-Benchmark verifying design redlines (docs/umx_design.md):
 *   1. Intra-process InlineRing small POD publish + take (< 1 us)
 *   2. Cross-process SHM ping-pong half-RTT busy-spin (< 1 us)
 *   3. Cross-process SHM ping-pong half-RTT sleeping kernel wakeup (< 10 us)
 *   4. Cross-process ZeroCopyRing 1 MB frame transfer (O(1) zero-copy)
 */

#include <umx/node.h>
#include <umx/topic.h>
#include <umx_pal/pal.h>

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#if UMX_ENABLE_SHM
#include <sys/stat.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>
#endif

namespace {

struct SmallPod {
  uint64_t t_send_ns;
  uint32_t seq;
  uint32_t pad;
  float data[4];
};
UMX_ASSERT_WIRE_POD(SmallPod, 32);

struct Percentiles {
  double p50_us;
  double p99_us;
  double p999_us;
  double mean_us;
};

Percentiles ComputeStats(std::vector<uint64_t> &samples_ns) {
  std::sort(samples_ns.begin(), samples_ns.end());
  const size_t n = samples_ns.size();
  double sum = 0.0;
  for (uint64_t v : samples_ns) sum += static_cast<double>(v);
  auto pct = [&](double p) -> double {
    size_t idx = static_cast<size_t>(p * static_cast<double>(n - 1));
    return static_cast<double>(samples_ns[idx]) / 1000.0;
  };
  return Percentiles{pct(0.50), pct(0.99), pct(0.999),
                     (sum / static_cast<double>(n)) / 1000.0};
}

void PrintRow(const char *label, const Percentiles &s, const char *budget) {
  std::printf("%-44s | P50: %6.3f us | P99: %6.3f us | P99.9: %6.3f us | mean: %6.3f us | target: %s\n",
              label, s.p50_us, s.p99_us, s.p999_us, s.mean_us, budget);
}

void BenchIntraProcess() {
  umx::NodeOptions opts{};
  opts.domain = "bench_inproc";
  umx::Node node(opts);

  umx::TopicQos qos{};
  qos.scope = umx::Scope::kProcess;
  qos.queue_depth = 16u;
  qos.durability = umx::Durability::kVolatile;
  const umx::Topic<SmallPod> kTopic("/bench/inproc", qos);

  auto pub = node.Advertise(kTopic);
  auto sub = node.Subscribe(kTopic);

  constexpr int kWarmup = 5000;
  constexpr int kIters = 100000;

  SmallPod in{};
  SmallPod out{};
  for (int i = 0; i < kWarmup; ++i) {
    in.seq = static_cast<uint32_t>(i);
    (void)pub.Publish(in);
    (void)sub.TryTake(&out);
  }

  std::vector<uint64_t> lat_ns;
  lat_ns.reserve(kIters);
  for (int i = 0; i < kIters; ++i) {
    in.seq = static_cast<uint32_t>(i);
    const uint64_t t0 = umx::pal::MonotonicTimeNs();
    (void)pub.Publish(in);
    (void)sub.TryTake(&out);
    const uint64_t t1 = umx::pal::MonotonicTimeNs();
    lat_ns.push_back(t1 - t0);
  }

  PrintRow("1. Intra-process InlineRing (32B Pub+Take)", ComputeStats(lat_ns),
           "< 1.0 us");
}

#if UMX_ENABLE_SHM
void BenchCrossProcessPingPong(const char *shm_dir, int mode) {
  // mode: 0 = busy-spin TryTake, 1 = hot WaitForData, 2 = cold-parked kernel futex wakeup
  const char *doms[3] = {"bench_xproc_spin", "bench_xproc_hot",
                         "bench_xproc_parked"};
  umx::NodeOptions opts{};
  opts.domain = doms[mode];
  opts.shm_dir = shm_dir;

  umx::TopicQos qos{};
  qos.scope = umx::Scope::kMachine;
  qos.queue_depth = 8u;
  qos.durability = umx::Durability::kVolatile;
  const umx::Topic<SmallPod> kPing("/bench/ping", qos);
  const umx::Topic<SmallPod> kPong("/bench/pong", qos);

  umx::Node parent(opts);
  auto ping_pub = parent.Advertise(kPing);
  auto pong_sub = parent.Subscribe(kPong);

  const int kWarmup = (mode == 2) ? 100 : 500;
  const int kIters = (mode == 2) ? 1000 : 10000;
  const int kTotal = kWarmup + kIters;

  const pid_t child = ::fork();
  if (child == 0) {
    umx::Node cnode(opts);
    auto ping_sub = cnode.Subscribe(kPing);
    auto pong_pub = cnode.Advertise(kPong);
    SmallPod msg{};
    for (int i = 0; i < kTotal; ++i) {
      if (mode != 0) {
        if (ping_sub.Take(&msg, -1) != UMX_OK) _exit(1);
      } else {
        while (ping_sub.TryTake(&msg) != UMX_OK) {
          umx::pal::CpuRelax();
        }
      }
      if (pong_pub.Publish(msg) != UMX_OK) _exit(2);
    }
    _exit(0);
  }

  while (ping_pub.SubscriberCount() == 0u) {
    umx::pal::ThreadYield();
  }

  std::vector<uint64_t> half_rtt_ns;
  half_rtt_ns.reserve(static_cast<size_t>(kIters));
  SmallPod in{};
  SmallPod out{};

  for (int i = 0; i < kTotal; ++i) {
    in.seq = static_cast<uint32_t>(i);
    if (mode == 2) {
      // Sleep 100 us so child finishes its short spin and genuinely parks in futex/os_sync.
      struct timespec ts = {0, 100000};
      ::nanosleep(&ts, nullptr);
    }
    const uint64_t t0 = umx::pal::MonotonicTimeNs();
    (void)ping_pub.Publish(in);
    if (mode != 0) {
      (void)pong_sub.Take(&out, -1);
    } else {
      while (pong_sub.TryTake(&out) != UMX_OK) {
        umx::pal::CpuRelax();
      }
    }
    const uint64_t t1 = umx::pal::MonotonicTimeNs();
    if (i >= kWarmup) {
      half_rtt_ns.push_back((t1 - t0) / 2u);
    }
  }

  int status = 0;
  ::waitpid(child, &status, 0);

  const char *labels[3] = {
      "2. Cross-proc SHM half-RTT (TryTake busy-spin)",
      "3. Cross-proc SHM half-RTT (WaitForData hot)",
      "4. Cross-proc SHM half-RTT (parked futex wake)",
  };
  PrintRow(labels[mode], ComputeStats(half_rtt_ns),
           mode == 0 ? "< 1.0 us" : "< 10.0 us");
}

void BenchCrossProcessZeroCopy1MB(const char *shm_dir) {
  umx::NodeOptions opts{};
  opts.domain = "bench_xproc_zc1m";
  opts.shm_dir = shm_dir;

  umx::BytesTopicQos bqos{};
  bqos.scope = umx::Scope::kMachine;
  bqos.queue_depth = 4u;
  bqos.arena_bytes = 4u * 1024u * 1024u;  // 4 MB circular ByteArena
  bqos.payload_align = 64u;
  bqos.durability = umx::Durability::kVolatile;
  const umx::BytesTopic kFrame("/bench/frame_1mb", bqos);

  umx::TopicQos aqos{};
  aqos.scope = umx::Scope::kMachine;
  aqos.queue_depth = 4u;
  aqos.durability = umx::Durability::kVolatile;
  const umx::Topic<SmallPod> kAck("/bench/frame_ack", aqos);

  umx::Node parent(opts);
  auto pub = parent.AdvertiseBytes(kFrame);
  auto ack_sub = parent.Subscribe(kAck);

  constexpr uint32_t kFrameSize = 1024u * 1024u;
  constexpr int kWarmup = 100;
  constexpr int kIters = 1000;
  constexpr int kTotal = kWarmup + kIters;

  const pid_t child = ::fork();
  if (child == 0) {
    umx::Node cnode(opts);
    auto sub = cnode.SubscribeBytes(kFrame);
    auto ack_pub = cnode.Advertise(kAck);
    for (int i = 0; i < kTotal; ++i) {
      umx::BytesView view;
      if (sub.TakeView(&view, -1) != UMX_OK) _exit(1);
      // Touch first and last byte to prove real zero-copy page visibility.
      const uint32_t check =
          static_cast<uint32_t>(view.bytes()[0]) + view.bytes()[view.size() - 1u];
      view.Release();
      SmallPod ack{};
      ack.seq = check;
      if (ack_pub.Publish(ack) != UMX_OK) _exit(2);
    }
    _exit(0);
  }

  while (pub.SubscriberCount() == 0u) {
    umx::pal::ThreadYield();
  }

  std::vector<uint64_t> half_rtt_ns;
  half_rtt_ns.reserve(kIters);
  SmallPod ack{};

  for (int i = 0; i < kTotal; ++i) {
    auto loan = pub.LoanBytes(kFrameSize);
    loan.bytes()[0] = static_cast<uint8_t>(i & 0xFF);
    loan.bytes()[kFrameSize - 1u] = static_cast<uint8_t>((i + 1) & 0xFF);
    const uint64_t t0 = umx::pal::MonotonicTimeNs();
    (void)loan.Send(kFrameSize);
    (void)ack_sub.Take(&ack, -1);
    const uint64_t t1 = umx::pal::MonotonicTimeNs();
    if (i >= kWarmup) {
      half_rtt_ns.push_back((t1 - t0) / 2u);
    }
  }

  int status = 0;
  ::waitpid(child, &status, 0);

  PrintRow("5. Cross-proc ZeroCopy 1 MB frame half-RTT",
           ComputeStats(half_rtt_ns), "< 10.0 us");
}
#endif

}  // namespace

int main() {
  std::printf("=== UMX v0.1 Latency Benchmark (WakeSupportsNativeWaitv=%s) ===\n",
              umx::WakeSupportsNativeWaitv() ? "true" : "false");
  BenchIntraProcess();
#if UMX_ENABLE_SHM
  char dir[128];
  std::snprintf(dir, sizeof(dir), "/tmp/umx_bench_%u",
                static_cast<unsigned>(::getpid()));
  ::mkdir(dir, 0700);
  BenchCrossProcessPingPong(dir, 0);
  BenchCrossProcessPingPong(dir, 1);
  BenchCrossProcessPingPong(dir, 2);
  BenchCrossProcessZeroCopy1MB(dir);
  char cmd[256];
  std::snprintf(cmd, sizeof(cmd), "rm -rf '%s'", dir);
  const int rc = std::system(cmd);
  (void)rc;
#endif
  return 0;
}
