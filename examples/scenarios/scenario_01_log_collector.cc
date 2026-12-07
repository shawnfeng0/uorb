/**
 * @file scenario_01_log_collector.cc
 * Scenario 1 (REQ-SCENARIO-01): In-process multi-thread log collector.
 *
 * Demonstrates:
 *  - MPMC log producers publishing structured log entries in-process (`Scope::kProcess`)
 *  - >= 2 independent log sinks (Console sink + File sink)
 *  - Both `OverflowPolicy::kOverwriteOldest` (drop old) and `OverflowPolicy::kRejectNew`
 *    (non-blocking drop new) with accurate drop accounting and zero blocking.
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

struct LogEntry {
  uint32_t producer_id;
  uint32_t seq;
  uint8_t level;
  uint8_t pad[3];
  char msg[64];
};
UMX_ASSERT_WIRE_POD(LogEntry, 76);

static int RunOverwriteOldestDemo(umx::Node &node) {
  umx::TopicQos qos{};
  qos.queue_depth = 16u;
  qos.overflow = umx::OverflowPolicy::kOverwriteOldest;
  qos.scope = umx::Scope::kProcess;

  umx::Topic<LogEntry> topic("/example/log/overwrite", qos);
  auto console_sink = node.Subscribe(topic, umx::ConsumePolicy::kSequential);
  auto file_sink = node.Subscribe(topic, umx::ConsumePolicy::kSequential);
  if (!console_sink || !file_sink) return 1;

  std::atomic<bool> done{false};
  std::atomic<uint32_t> console_cnt{0};
  std::atomic<uint32_t> file_cnt{0};

  std::thread t_console([&] {
    while (!done.load(std::memory_order_acquire) || console_sink.HasData()) {
      LogEntry e{};
      if (console_sink.TryTake(&e) == UMX_OK) {
        console_cnt.fetch_add(1u, std::memory_order_relaxed);
      } else {
        umx::pal::ThreadYield();
      }
    }
  });

  std::thread t_file([&] {
    // Simulate slow disk flush causing oldest entries to be dropped cleanly
    std::this_thread::sleep_for(std::chrono::milliseconds(8));
    while (!done.load(std::memory_order_acquire) || file_sink.HasData()) {
      LogEntry e{};
      if (file_sink.TryTake(&e) == UMX_OK) {
        file_cnt.fetch_add(1u, std::memory_order_relaxed);
      } else {
        umx::pal::ThreadYield();
      }
    }
  });

  constexpr uint32_t kPerProducer = 50u;
  auto produce = [&](uint32_t pid) {
    auto pub = node.Advertise(topic);
    for (uint32_t i = 0u; i < kPerProducer; ++i) {
      LogEntry e{};
      e.producer_id = pid;
      e.seq = i;
      e.level = static_cast<uint8_t>(i % 4u);
      std::snprintf(e.msg, sizeof(e.msg), "worker%u event #%u", pid, i);
      pub.Publish(e);
    }
  };

  std::thread p0(produce, 0u);
  std::thread p1(produce, 1u);
  p0.join();
  p1.join();
  done.store(true, std::memory_order_release);
  t_console.join();
  t_file.join();

  std::printf("[Scenario 01 / OverwriteOldest] published=%u | console(rx=%u, drop=%llu) | file(rx=%u, drop=%llu)\n",
              kPerProducer * 2u, console_cnt.load(),
              static_cast<unsigned long long>(console_sink.dropped_count()),
              file_cnt.load(),
              static_cast<unsigned long long>(file_sink.dropped_count()));
  return (console_cnt.load() + console_sink.dropped_count() == kPerProducer * 2u &&
          file_cnt.load() + file_sink.dropped_count() == kPerProducer * 2u)
             ? 0
             : 2;
}

static int RunRejectNewDemo(umx::Node &node) {
  umx::TopicQos qos{};
  qos.queue_depth = 8u;
  qos.overflow = umx::OverflowPolicy::kRejectNew;
  qos.scope = umx::Scope::kProcess;

  umx::Topic<LogEntry> topic("/example/log/reject_new", qos);
  auto console_sink = node.Subscribe(topic);
  auto file_sink = node.Subscribe(topic);
  auto pub = node.Advertise(topic);
  if (!console_sink || !file_sink || !pub) return 3;

  uint32_t accepted = 0u;
  uint32_t rejected = 0u;
  for (uint32_t i = 0u; i < 20u; ++i) {
    LogEntry e{0u, i, 2u, {}, "burst log"};
    if (pub.Publish(e) == UMX_OK) {
      ++accepted;
    } else {
      ++rejected;
    }
  }

  uint32_t drained_c = 0u, drained_f = 0u;
  LogEntry out{};
  while (console_sink.TryTake(&out) == UMX_OK) ++drained_c;
  while (file_sink.TryTake(&out) == UMX_OK) ++drained_f;

  std::printf("[Scenario 01 / RejectNew]       accepted=%u, dropped_new=%u | console_rx=%u, file_rx=%u\n",
              accepted, rejected, drained_c, drained_f);
  return (accepted == 8u && rejected == 12u && drained_c == 8u && drained_f == 8u)
             ? 0
             : 4;
}

int main() {
  umx::NodeOptions opts{};
  opts.domain = "example_scen01_log";
  umx::Node node(opts);
  if (!node) return 1;

  int rc = RunOverwriteOldestDemo(node);
  if (rc != 0) return rc;
  return RunRejectNewDemo(node);
}
