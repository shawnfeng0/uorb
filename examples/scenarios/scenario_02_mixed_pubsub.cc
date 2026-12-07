/**
 * @file scenario_02_mixed_pubsub.cc
 * Scenario 2 (REQ-SCENARIO-02): Mixed reliability Pub/Sub + Kafka ConsumerGroup.
 *
 * Demonstrates:
 *  - Strict control commands (`RetentionPolicy::kAtLeastOneConsumed`, 0 drops)
 *  - High-rate lossy sensor telemetry (`OverflowPolicy::kOverwriteOldest`)
 *  - Same topic hosting a strict audit subscriber, a stalled best-effort monitor,
 *    and a 2-worker competing Kafka-style consumer group (`group_id = 10`).
 */

#include <umx/node.h>
#include <umx/topic.h>
#include <umx_pal/pal.h>

#include <atomic>
#include <cstdint>
#include <cstdio>
#include <thread>

struct CommandMsg {
  uint32_t seq;
  uint32_t opcode;
};
UMX_ASSERT_WIRE_POD(CommandMsg, 8);

struct SensorMsg {
  uint32_t seq;
  float temp_c;
};
UMX_ASSERT_WIRE_POD(SensorMsg, 8);

int main() {
  umx::NodeOptions opts{};
  opts.domain = "example_scen02_mixed";
  umx::Node node(opts);
  if (!node) return 1;

  // 1) Critical command channel with RetentionPolicy::kAtLeastOneConsumed
  umx::TopicQos cmd_qos{};
  cmd_qos.queue_depth = 8u;
  cmd_qos.overflow = umx::OverflowPolicy::kOverwriteOldest;
  cmd_qos.retention = umx::RetentionPolicy::kAtLeastOneConsumed;
  cmd_qos.durability = umx::Durability::kTransientLocal;
  cmd_qos.scope = umx::Scope::kProcess;

  umx::Topic<CommandMsg> cmd_topic("/example/ctrl/cmd", cmd_qos);
  auto cmd_pub = node.Advertise(cmd_topic);
  for (uint32_t i = 1u; i <= 4u; ++i) {
    cmd_pub.Publish(CommandMsg{i, 0x10u + i});
  }

  umx::SubscribeOptions strict_earliest{};
  strict_earliest.delivery = umx::DeliveryMode::kStrict;
  strict_earliest.start_pos = umx::StartPosition::kFromEarliest;
  auto cmd_sub = node.Subscribe(cmd_topic, strict_earliest);

  uint32_t cmd_rx = 0u;
  CommandMsg c{};
  while (cmd_sub.TryTake(&c) == UMX_OK) ++cmd_rx;

  // 2) Lossy high-rate sensor telemetry (never blocks publisher)
  umx::TopicQos sens_qos{};
  sens_qos.queue_depth = 4u;
  sens_qos.overflow = umx::OverflowPolicy::kOverwriteOldest;
  sens_qos.scope = umx::Scope::kProcess;
  umx::Topic<SensorMsg> sens_topic("/example/sensor/temp", sens_qos);
  auto sens_pub = node.Advertise(sens_topic);
  auto sens_sub = node.Subscribe(sens_topic, umx::ConsumePolicy::kLatest);
  for (uint32_t i = 1u; i <= 50u; ++i) {
    sens_pub.Publish(SensorMsg{i, 25.0f + 0.1f * i});
  }
  SensorMsg latest_s{};
  sens_sub.TryTake(&latest_s);

  // 3) Same topic with mixed kStrict + stalled kBestEffort + competing group
  umx::TopicQos bus_qos{};
  bus_qos.queue_depth = 8u;
  bus_qos.overflow = umx::OverflowPolicy::kOverwriteOldest;
  bus_qos.scope = umx::Scope::kProcess;
  umx::Topic<CommandMsg> bus_topic("/example/bus/mixed", bus_qos);
  auto bus_pub = node.Advertise(bus_topic);

  umx::SubscribeOptions audit_opts{};
  audit_opts.delivery = umx::DeliveryMode::kStrict;
  auto audit_sub = node.Subscribe(bus_topic, audit_opts);

  umx::SubscribeOptions dbg_opts{};
  dbg_opts.delivery = umx::DeliveryMode::kBestEffort;
  auto dbg_sub = node.Subscribe(bus_topic, dbg_opts);

  umx::SubscribeOptions grp_opts{};
  grp_opts.delivery = umx::DeliveryMode::kStrict;
  grp_opts.group_id = 10u;
  auto worker_a = node.Subscribe(bus_topic, grp_opts);
  auto worker_b = node.Subscribe(bus_topic, grp_opts);

  constexpr uint32_t kJobs = 40u;
  std::atomic<bool> done{false};
  std::atomic<uint32_t> audit_cnt{0}, wa_cnt{0}, wb_cnt{0};

  std::thread ta([&] {
    while (!done.load(std::memory_order_acquire) || audit_sub.HasData()) {
      CommandMsg m{};
      if (audit_sub.TryTake(&m) == UMX_OK) audit_cnt.fetch_add(1u);
      else umx::pal::ThreadYield();
    }
  });
  std::thread tw1([&] {
    while (!done.load(std::memory_order_acquire) || worker_a.HasData()) {
      CommandMsg m{};
      if (worker_a.TryTake(&m) == UMX_OK) wa_cnt.fetch_add(1u);
      else umx::pal::ThreadYield();
    }
  });
  std::thread tw2([&] {
    while (!done.load(std::memory_order_acquire) || worker_b.HasData()) {
      CommandMsg m{};
      if (worker_b.TryTake(&m) == UMX_OK) wb_cnt.fetch_add(1u);
      else umx::pal::ThreadYield();
    }
  });

  for (uint32_t i = 1u; i <= kJobs; ++i) {
    uint32_t spin = 0u;
    while (bus_pub.Publish(CommandMsg{i, 1u}) == UMX_ERR_FULL) {
      umx::pal::SpinBackoffStep(spin++);
    }
  }
  done.store(true, std::memory_order_release);
  ta.join();
  tw1.join();
  tw2.join();

  CommandMsg dbg_late{};
  dbg_sub.TryTake(&dbg_late);

  std::printf(
      "[Scenario 02] cmd_rx=%u | sensor_latest=%u (drop=%llu) | "
      "mixed: audit=%u, group(w1=%u + w2=%u = %u), stalled_dbg_drop=%llu\n",
      cmd_rx, latest_s.seq,
      static_cast<unsigned long long>(sens_sub.dropped_count()),
      audit_cnt.load(), wa_cnt.load(), wb_cnt.load(),
      wa_cnt.load() + wb_cnt.load(),
      static_cast<unsigned long long>(dbg_sub.dropped_count()));

  return (cmd_rx == 4u && latest_s.seq == 50u && audit_cnt.load() == kJobs &&
          wa_cnt.load() + wb_cnt.load() == kJobs && dbg_sub.dropped_count() > 0u)
             ? 0
             : 2;
}
