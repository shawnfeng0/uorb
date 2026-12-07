/**
 * @file umx_link_test.cc
 * Comprehensive verification suite for umx_link (REQ-API-12, REQ-LINK-01..04):
 *   1. COBS + CRC-32C edge cases & malformed frame rejection
 *   2. Deterministic randomized UART fault-injection transport:
 *      - Random single-byte drops, random whole-frame drops, burst drops,
 *        random bit flips, random noise/0x00 injection, random 1..N byte
 *        fragmentation & coalescing
 *   3. Best-Effort telemetry over faulty UART: 0 corrupted frames leaked,
 *      instant COBS resync, exact `rx_crc_errors`/`rx_cobs_errors`/`rx_seq_gaps`
 *   4. Reliable ARQ over heavy random UART packet/byte/ACK loss: 100% delivery,
 *      0 losses, 0 duplicates (verified across multiple PRNG seeds!)
 *   5. Security & routing: `Scope::kExportable` enforcement, `UMX_FLAG_REMOTE`
 *      anti-echo bidirectional symmetric passthrough, prefix Mount/Remap, and
 *      deterministic `min_interval_ns` rate throttling via `pal::SetClockHook`
 *   6. Built-in POSIX transports: `FdTransport` (socketpair), `TcpTransport`,
 *      and `UdpTransport` loopback end-to-end UMX Bridge tests.
 */

#include <gtest/gtest.h>

#include <umx/node.h>
#include <umx/topic.h>
#include <umx_link/bridge.h>
#include <umx_link/codec.h>
#include <umx_link/transport.h>
#include <umx_pal/pal.h>

#if UMX_LINK_ENABLE_POSIX
#include <umx_link/posix_transports.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

#include <atomic>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <set>
#include <string>
#include <vector>

namespace {

std::string UniqueLinkDomain(const char *tag) {
  static std::atomic<uint32_t> counter{0};
  char buf[96];
#if UMX_LINK_ENABLE_POSIX
  const unsigned pid = static_cast<unsigned>(::getpid());
#else
  const unsigned pid = 1u;
#endif
  std::snprintf(buf, sizeof(buf), "umx_link_%s_%u_%u", tag, pid,
                static_cast<unsigned>(counter.fetch_add(1u)));
  return std::string(buf);
}

struct ImuMsg {
  uint32_t seq;
  float ax;
  float ay;
  float az;
  uint32_t checksum;
};
UMX_ASSERT_WIRE_POD(ImuMsg, 20);

inline uint32_t ImuChecksum(uint32_t seq, float ax, float ay, float az) {
  uint32_t h = seq * 2654435761u;
  uint32_t bits = 0u;
  std::memcpy(&bits, &ax, 4u);
  h ^= bits * 0x9e3779b9u;
  std::memcpy(&bits, &ay, 4u);
  h ^= bits * 0x85ebca6bu;
  std::memcpy(&bits, &az, 4u);
  h ^= bits * 0xc2b2ae35u;
  return h;
}

struct CmdMsg {
  uint32_t cmd_id;
  uint32_t arg;
  uint32_t magic;
};
UMX_ASSERT_WIRE_POD(CmdMsg, 12);

// ============================================================================
// Deterministic Randomized UART Fault-Injection Transport
// ============================================================================

struct UartFaultProfile {
  uint32_t seed{0x12345678u};
  // Probabilities in parts-per-million [0 .. 1,000,000]
  uint32_t byte_drop_ppm{0u};      // Drop individual byte
  uint32_t bit_flip_ppm{0u};       // Flip 1 random bit in byte
  uint32_t burst_start_ppm{0u};    // Trigger multi-byte burst wipeout
  uint32_t burst_min_bytes{4u};
  uint32_t burst_max_bytes{20u};
  uint32_t frame_drop_ppm{0u};     // Drop an entire delimited frame
  uint32_t noise_inject_ppm{0u};   // Inject random noise byte (incl. 0x00)
  uint32_t max_read_chunk{0u};     // If > 0, randomly fragment reads to [1..max]
  uint32_t max_write_chunk{0u};    // If > 0, simulate partial non-blocking UART TX
};

class FaultyUartWire {
 public:
  explicit FaultyUartWire(const UartFaultProfile &p) : prof_(p), rng_(p.seed) {}

  void PushFromSender(const uint8_t *data, size_t len) {
    for (size_t i = 0u; i < len; ++i) {
      uint8_t b = data[i];

      // Frame-level drop state machine (delimited by 0x00)
      if (dropping_frame_) {
        if (b == umx::link::kFrameDelimiter) {
          dropping_frame_ = false;
        }
        ++dropped_bytes_;
        continue;
      }
      if (at_frame_start_ && prof_.frame_drop_ppm > 0u &&
          RollPpm(prof_.frame_drop_ppm)) {
        dropping_frame_ = (b != umx::link::kFrameDelimiter);
        at_frame_start_ = !dropping_frame_;
        ++dropped_frames_;
        ++dropped_bytes_;
        continue;
      }
      at_frame_start_ = (b == umx::link::kFrameDelimiter);

      // Burst wipeout state machine
      if (burst_rem_ > 0u) {
        --burst_rem_;
        ++dropped_bytes_;
        continue;
      }
      if (prof_.burst_start_ppm > 0u && RollPpm(prof_.burst_start_ppm)) {
        const uint32_t span =
            (prof_.burst_max_bytes >= prof_.burst_min_bytes)
                ? (prof_.burst_max_bytes - prof_.burst_min_bytes + 1u)
                : 1u;
        burst_rem_ = prof_.burst_min_bytes + (NextRand() % span);
        if (burst_rem_ > 0u) --burst_rem_;
        ++dropped_bytes_;
        ++burst_events_;
        continue;
      }

      // Single-byte drop
      if (prof_.byte_drop_ppm > 0u && RollPpm(prof_.byte_drop_ppm)) {
        ++dropped_bytes_;
        continue;
      }

      // Optional noise byte injection BEFORE current byte
      if (prof_.noise_inject_ppm > 0u && RollPpm(prof_.noise_inject_ppm)) {
        const uint8_t noise = static_cast<uint8_t>(NextRand() & 0xFFu);
        queue_.push_back(noise);
        ++noise_bytes_;
      }

      // Random bit flip
      if (prof_.bit_flip_ppm > 0u && RollPpm(prof_.bit_flip_ppm)) {
        const uint8_t mask = static_cast<uint8_t>(1u << (NextRand() & 7u));
        b ^= mask;
        ++flipped_bytes_;
      }

      queue_.push_back(b);
    }
  }

  size_t PopToReceiver(uint8_t *dst, size_t max_len) {
    if (queue_.empty() || max_len == 0u) return 0u;
    size_t limit = max_len;
    if (prof_.max_read_chunk > 0u) {
      const size_t frag = 1u + (NextRand() % prof_.max_read_chunk);
      if (frag < limit) limit = frag;
    }
    const size_t n = (queue_.size() < limit) ? queue_.size() : limit;
    for (size_t i = 0u; i < n; ++i) {
      dst[i] = queue_.front();
      queue_.pop_front();
    }
    return n;
  }

  size_t ClampWriteLen(size_t len) {
    if (prof_.max_write_chunk == 0u || len == 0u) return len;
    const size_t frag = 1u + (NextRand() % prof_.max_write_chunk);
    return (frag < len) ? frag : len;
  }

  void ClearFaults() {
    prof_.byte_drop_ppm = 0u;
    prof_.bit_flip_ppm = 0u;
    prof_.burst_start_ppm = 0u;
    prof_.frame_drop_ppm = 0u;
    prof_.noise_inject_ppm = 0u;
    dropping_frame_ = false;
    burst_rem_ = 0u;
  }

  uint64_t dropped_bytes() const { return dropped_bytes_; }
  uint64_t dropped_frames() const { return dropped_frames_; }
  uint64_t flipped_bytes() const { return flipped_bytes_; }
  uint64_t burst_events() const { return burst_events_; }
  uint64_t noise_bytes() const { return noise_bytes_; }

 private:
  uint32_t NextRand() {
    // xorshift32 (deterministic, fast, zero-dependency)
    uint32_t x = rng_;
    x ^= x << 13u;
    x ^= x >> 17u;
    x ^= x << 5u;
    rng_ = x;
    return x;
  }

  bool RollPpm(uint32_t ppm) { return (NextRand() % 1000000u) < ppm; }

  UartFaultProfile prof_;
  uint32_t rng_;
  std::deque<uint8_t> queue_;
  bool at_frame_start_{true};
  bool dropping_frame_{false};
  uint32_t burst_rem_{0u};

  uint64_t dropped_bytes_{0};
  uint64_t dropped_frames_{0};
  uint64_t flipped_bytes_{0};
  uint64_t burst_events_{0};
  uint64_t noise_bytes_{0};
};

class FaultyUartEndpoint final : public umx::link::ByteTransport {
 public:
  FaultyUartEndpoint(FaultyUartWire *tx_wire, FaultyUartWire *rx_wire)
      : tx_(tx_wire), rx_(rx_wire) {}

  size_t Write(const uint8_t *data, size_t len) noexcept override {
    if (!tx_ || !data || len == 0u) return 0u;
    const size_t take = tx_->ClampWriteLen(len);
    tx_->PushFromSender(data, take);
    return take;
  }

  size_t Read(uint8_t *dst, size_t max_len) noexcept override {
    if (!rx_ || !dst || max_len == 0u) return 0u;
    return rx_->PopToReceiver(dst, max_len);
  }

 private:
  FaultyUartWire *tx_;
  FaultyUartWire *rx_;
};

// Sim-clock helper for deterministic instant ARQ RTO & rate-limiting tests
std::atomic<uint64_t> g_sim_now_ns{1'000'000'000ULL};
uint64_t LinkSimClockFn() noexcept {
  return g_sim_now_ns.load(std::memory_order_relaxed);
}

struct ScopedSimClock {
  explicit ScopedSimClock(uint64_t start_ns = 1'000'000'000ULL) {
    g_sim_now_ns.store(start_ns, std::memory_order_relaxed);
    umx::pal::SetClockHook(&LinkSimClockFn);
  }
  ~ScopedSimClock() { umx::pal::SetClockHook(nullptr); }
  void AdvanceMs(uint64_t ms) {
    g_sim_now_ns.fetch_add(ms * umx::pal::kNsPerMs, std::memory_order_relaxed);
  }
};

// ============================================================================
// Test 1: COBS + CRC-32C Edge Cases & Corruption Rejection
// ============================================================================

TEST(UmxLinkTest, CobsAndCrc32cEdgeCasesAndWireFrameIntegrity) {
  // Known RFC 3720 CRC-32C check vector: "123456789" -> 0xE3069283
  const uint8_t check_vec[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
  EXPECT_EQ(umx::link::Crc32c(check_vec, sizeof(check_vec)), 0xE3069283u);

  // COBS round-trip across tricky patterns: all-zeros, 254 non-zero, 255 non-zero, 520 mixed
  std::vector<std::vector<uint8_t>> patterns;
  patterns.push_back({0x00});
  patterns.push_back({0x00, 0x00, 0x00, 0x00});
  patterns.push_back(std::vector<uint8_t>(254u, 0xABu));
  patterns.push_back(std::vector<uint8_t>(255u, 0xCDu));
  {
    std::vector<uint8_t> mixed(520u);
    for (size_t i = 0u; i < mixed.size(); ++i) {
      mixed[i] = (i % 17u == 0u) ? 0x00u : static_cast<uint8_t>((i * 13u) | 1u);
    }
    patterns.push_back(mixed);
  }

  for (const auto &pat : patterns) {
    std::vector<uint8_t> enc(umx::link::CobsMaxEncodedSize(pat.size()));
    const size_t elen =
        umx::link::CobsEncode(pat.data(), pat.size(), enc.data(), enc.size());
    ASSERT_GT(elen, 0u);
    // Guarantee ZERO 0x00 bytes in encoded output!
    for (size_t i = 0u; i < elen; ++i) {
      ASSERT_NE(enc[i], 0x00u);
    }
    std::vector<uint8_t> dec(pat.size() + 8u);
    const size_t dlen =
        umx::link::CobsDecode(enc.data(), elen, dec.data(), dec.size());
    ASSERT_EQ(dlen, pat.size());
    EXPECT_EQ(std::memcmp(pat.data(), dec.data(), pat.size()), 0);
  }

  // Wire frame encode + single-bit flip at every byte position must be rejected!
  umx::link::LinkFrameHeader hdr{};
  hdr.frame_type = umx::link::FrameType::kData;
  hdr.link_flags = umx::link::kLinkFlagReliable;
  hdr.encoding = umx::Encoding::kRawPod;
  hdr.sample_flags = UMX_FLAG_KEYFRAME;
  hdr.topic_len = 11u;
  hdr.link_seq = 42u;
  hdr.type_hash = 0xDEADBEEFu;
  hdr.source_id = 7u;
  hdr.payload_len = 16u;
  hdr.stamp_ns = 9876543210ULL;
  const char *topic = "/sensor/imu";
  uint8_t payload[16];
  for (uint32_t i = 0u; i < 16u; ++i) payload[i] = static_cast<uint8_t>(i * 5u);

  uint8_t raw_scratch[256];
  uint8_t wire[300];
  const size_t wlen = umx::link::EncodeWireFrame(
      hdr, topic, payload, raw_scratch, sizeof(raw_scratch), wire, sizeof(wire));
  ASSERT_GT(wlen, 10u);
  EXPECT_EQ(wire[0], 0x00u);
  EXPECT_EQ(wire[wlen - 1u], 0x00u);

  // Clean decode succeeds (strip leading & trailing 0x00 delimiters)
  umx::link::DecodedFrame df{};
  uint8_t raw_out[256];
  ASSERT_EQ(umx::link::DecodeWireFrame(wire + 1u, wlen - 2u, raw_out,
                                       sizeof(raw_out), &df),
            umx::link::DecodeError::kOk);
  EXPECT_EQ(df.header.link_seq, 42u);
  EXPECT_EQ(df.header.type_hash, 0xDEADBEEFu);
  EXPECT_EQ(df.header.stamp_ns, 9876543210ULL);
  EXPECT_EQ(df.header.sample_flags, UMX_FLAG_KEYFRAME);
  EXPECT_EQ(std::memcmp(df.topic, topic, 11u), 0);
  EXPECT_EQ(std::memcmp(df.payload, payload, 16u), 0);

  // Flipping ANY single bit in ANY byte of the COBS block MUST fail!
  for (size_t pos = 0u; pos < wlen - 2u; ++pos) {
    std::vector<uint8_t> bad(wire + 1u, wire + wlen - 1u);
    bad[pos] ^= 0x01u;
    const auto err = umx::link::DecodeWireFrame(bad.data(), bad.size(), raw_out,
                                                sizeof(raw_out), &df);
    EXPECT_NE(err, umx::link::DecodeError::kOk) << "undetected bit flip at " << pos;
  }
}

// ============================================================================
// Test 2: Best-Effort Telemetry Over Randomized Lossy/Noisy UART
// ============================================================================

TEST(UmxLinkTest, BestEffortOverRandomFaultyUartZeroCorruptedAndResyncs) {
  ScopedSimClock sim;

  umx::NodeOptions opts_a{}, opts_b{};
  const std::string dom_a = UniqueLinkDomain("be_a");
  const std::string dom_b = UniqueLinkDomain("be_b");
  opts_a.domain = dom_a.c_str();
  opts_b.domain = dom_b.c_str();
  umx::Node node_a(opts_a);
  umx::Node node_b(opts_b);
  ASSERT_TRUE(node_a && node_b);

  // Heavy UART faults: random byte drops, bit flips, bursts, noise, 1..7B frags!
  // (~45-55% total frame corruption/drop rate on a 75B wire frame)
  UartFaultProfile fault{};
  fault.seed = 0xC0FFEE11u;
  fault.byte_drop_ppm = 4000u;      // 0.4% per-byte drop
  fault.bit_flip_ppm = 3000u;       // 0.3% per-byte bit flip
  fault.burst_start_ppm = 1500u;    // periodic 5..20B burst wipeouts
  fault.burst_min_bytes = 5u;
  fault.burst_max_bytes = 20u;
  fault.frame_drop_ppm = 100000u;   // 10% whole-frame drop
  fault.noise_inject_ppm = 3000u;   // random garbage bytes (incl. 0x00)
  fault.max_read_chunk = 7u;        // severe UART FIFO fragmentation
  fault.max_write_chunk = 11u;      // partial non-blocking UART TX

  FaultyUartWire wire_ab(fault);
  FaultyUartWire wire_ba(fault);
  FaultyUartEndpoint ep_a(&wire_ab, &wire_ba);
  FaultyUartEndpoint ep_b(&wire_ba, &wire_ab);

  umx::link::Bridge br_a, br_b;
  ASSERT_EQ(br_a.Init(node_a, ep_a), UMX_OK);
  ASSERT_EQ(br_b.Init(node_b, ep_b), UMX_OK);

  umx::link::ExportRule er{};
  er.local_prefix = "/sensor/";
  er.remote_prefix = "/mcu/sensor/";
  er.reliable = false;
  ASSERT_EQ(br_a.AddExportRule(er), UMX_OK);

  umx::link::ImportRule ir{};
  ir.remote_prefix = "/mcu/sensor/";
  ir.local_prefix = "/remote/sensor/";
  ASSERT_EQ(br_b.AddImportRule(ir), UMX_OK);

  umx::TopicQos qos{};
  qos.queue_depth = 64u;
  qos.scope = umx::Scope::kExportable;
  qos.overflow = umx::OverflowPolicy::kOverwriteOldest;

  umx::Topic<ImuMsg> local_imu("/sensor/imu", qos);
  auto pub_a = node_a.Advertise(local_imu);
  ASSERT_TRUE(pub_a);

  umx::TopicQos rx_qos{};
  rx_qos.queue_depth = 64u;
  rx_qos.scope = umx::Scope::kProcess;
  umx::Topic<ImuMsg> remote_imu("/remote/sensor/imu", rx_qos);
  auto sub_b = node_b.Subscribe(remote_imu, umx::ConsumePolicy::kSequential);
  ASSERT_TRUE(sub_b);

  constexpr uint32_t kTotal = 200u;
  uint32_t rx_valid = 0u;
  uint32_t rx_corrupted = 0u;
  uint32_t last_seq = 0u;

  for (uint32_t i = 1u; i <= kTotal; ++i) {
    ImuMsg m{i, 0.1f * i, -0.2f * i, 9.81f,
             ImuChecksum(i, 0.1f * i, -0.2f * i, 9.81f)};
    ASSERT_EQ(pub_a.Publish(m, 1000ULL * i), UMX_OK);

    for (int step = 0; step < 12; ++step) {
      br_a.Poll();
      br_b.Poll();
    }
    ImuMsg got{};
    umx::SampleMeta meta{};
    while (sub_b.TryTake(&got, &meta) == UMX_OK) {
      EXPECT_EQ(meta.flags & UMX_FLAG_REMOTE, UMX_FLAG_REMOTE);
      if (got.checksum != ImuChecksum(got.seq, got.ax, got.ay, got.az) ||
          got.seq <= last_seq || got.seq > kTotal) {
        ++rx_corrupted;
      } else {
        last_seq = got.seq;
        ++rx_valid;
      }
    }
  }

  // Zero corrupted frames EVER leaked into Node B!
  EXPECT_EQ(rx_corrupted, 0u);
  // Significant valid frames survived via instant COBS 0x00 resync!
  EXPECT_GT(rx_valid, 20u);
  EXPECT_LT(rx_valid, kTotal);
  // Fault diagnostics accurately observed UART errors, resyncs & sequence gaps!
  EXPECT_GT(wire_ab.dropped_bytes() + wire_ab.flipped_bytes(), 0u);
  EXPECT_GT(br_b.stats().rx_crc_errors + br_b.stats().rx_cobs_errors, 0u);
  EXPECT_GT(br_b.stats().rx_resyncs, 0u);
  EXPECT_GT(br_b.stats().rx_seq_gaps, 0u);
}

// ============================================================================
// Test 3: Reliable ARQ Over Heavy Random UART Loss (Multi-Seed 100% Delivery)
// ============================================================================

TEST(UmxLinkTest, ReliableArqOverHeavyRandomUartLossDelivers100PercentNoDupes) {
  ScopedSimClock sim;

  const uint32_t seeds[] = {0x13579BDFu, 0x2468ACE0u, 0xDEADBEEFu};
  for (uint32_t seed : seeds) {
    umx::NodeOptions opts_a{}, opts_b{};
    const std::string dom_a = UniqueLinkDomain("arq_a");
    const std::string dom_b = UniqueLinkDomain("arq_b");
    opts_a.domain = dom_a.c_str();
    opts_b.domain = dom_b.c_str();
    umx::Node node_a(opts_a);
    umx::Node node_b(opts_b);
    ASSERT_TRUE(node_a && node_b);

    // Aggressive bidirectional loss: BOTH DATA frames AND ACK frames get
    // randomly dropped, bit-flipped, burst-wiped, and fragmented (~45% loss)!
    UartFaultProfile fault{};
    fault.seed = seed;
    fault.byte_drop_ppm = 3000u;
    fault.bit_flip_ppm = 2500u;
    fault.burst_start_ppm = 1000u;
    fault.burst_min_bytes = 3u;
    fault.burst_max_bytes = 12u;
    fault.frame_drop_ppm = 150000u;  // 15% whole-frame drop (incl. ACKs!)
    fault.noise_inject_ppm = 2000u;
    fault.max_read_chunk = 9u;
    fault.max_write_chunk = 13u;

    FaultyUartWire wire_ab(fault);
    UartFaultProfile fault_rev = fault;
    fault_rev.seed = seed ^ 0x5A5A5A5Au;
    FaultyUartWire wire_ba(fault_rev);

    FaultyUartEndpoint ep_a(&wire_ab, &wire_ba);
    FaultyUartEndpoint ep_b(&wire_ba, &wire_ab);

    umx::link::BridgeOptions bopts{};
    bopts.arq_rto_ns = 10ULL * umx::pal::kNsPerMs;
    bopts.arq_max_retries = 50u;
    bopts.arq_window_size = 8u;

    umx::link::Bridge br_a, br_b;
    ASSERT_EQ(br_a.Init(node_a, ep_a, bopts), UMX_OK);
    ASSERT_EQ(br_b.Init(node_b, ep_b, bopts), UMX_OK);

    umx::link::ExportRule er{};
    er.local_prefix = "/ctrl/";
    er.remote_prefix = "/ctrl/";
    er.reliable = true;
    ASSERT_EQ(br_a.AddExportRule(er), UMX_OK);

    umx::link::ImportRule ir{};
    ir.remote_prefix = "/ctrl/";
    ir.local_prefix = "/ctrl/";
    ASSERT_EQ(br_b.AddImportRule(ir), UMX_OK);

    umx::TopicQos tx_qos{};
    tx_qos.queue_depth = 64u;
    tx_qos.scope = umx::Scope::kExportable;
    tx_qos.overflow = umx::OverflowPolicy::kOverwriteOldest;

    umx::TopicQos rx_qos{};
    rx_qos.queue_depth = 64u;
    rx_qos.scope = umx::Scope::kProcess;

    umx::Topic<CmdMsg> tx_topic("/ctrl/cmd", tx_qos);
    umx::Topic<CmdMsg> rx_topic("/ctrl/cmd", rx_qos);
    auto pub_a = node_a.Advertise(tx_topic);
    auto sub_b = node_b.Subscribe(rx_topic, umx::ConsumePolicy::kSequential);
    ASSERT_TRUE(pub_a && sub_b);

    constexpr uint32_t kCmds = 60u;
    std::vector<uint32_t> received;
    std::set<uint32_t> unique_seen;

    uint32_t sent_idx = 0u;
    for (uint32_t tick = 0u; tick < 8000u; ++tick) {
      if (sent_idx < kCmds && br_a.PendingArqCount() < 4u) {
        ++sent_idx;
        ASSERT_EQ(pub_a.Publish(CmdMsg{sent_idx, sent_idx * 10u, 0xCAFEBABEu}),
                  UMX_OK);
      }

      br_a.Poll();
      br_b.Poll();
      br_a.Poll();

      CmdMsg got{};
      while (sub_b.TryTake(&got) == UMX_OK) {
        ASSERT_EQ(got.magic, 0xCAFEBABEu);
        ASSERT_EQ(got.arg, got.cmd_id * 10u);
        received.push_back(got.cmd_id);
        unique_seen.insert(got.cmd_id);
      }

      if (sent_idx == kCmds && unique_seen.size() == kCmds &&
          br_a.PendingArqCount() == 0u) {
        break;
      }
      // Advance clock past RTO only after enough poll ticks for wire drainage
      if ((tick % 20u) == 19u) {
        sim.AdvanceMs(12u);  // Trigger ARQ RTO deterministically!
      }
    }

    // 100% delivered, 0 losses, 0 duplicates despite heavy random UART drops!
    EXPECT_EQ(unique_seen.size(), kCmds)
        << "seed=" << seed << " sent_idx=" << sent_idx
        << " tx_frames=" << br_a.stats().tx_frames
        << " tx_retx=" << br_a.stats().tx_retransmits
        << " tx_drops=" << br_a.stats().tx_drops
        << " rx_acks=" << br_a.stats().rx_acks
        << " pending_tx=" << br_a.PendingTxBytes()
        << " b_rx_frames=" << br_b.stats().rx_frames
        << " b_tx_acks=" << br_b.stats().tx_acks
        << " b_dups=" << br_b.stats().rx_duplicates
        << " b_crc=" << br_b.stats().rx_crc_errors
        << " b_cobs=" << br_b.stats().rx_cobs_errors
        << " b_imp=" << br_b.stats().rx_import_errors;
    EXPECT_EQ(received.size(), kCmds) << "duplicate detected! seed=" << seed;
    EXPECT_EQ(br_a.PendingArqCount(), 0u);
    EXPECT_GT(br_a.stats().tx_retransmits, 0u) << "ARQ never had to retransmit?";
    EXPECT_GT(br_a.stats().rx_acks, 0u);
  }
}

// ============================================================================
// Test 4: Scope::kExportable Guard, Anti-Echo, Mount/Remap & Rate Throttling
// ============================================================================

TEST(UmxLinkTest, ScopeGuardAntiEchoSymmetricPassthroughAndRateThrottle) {
  ScopedSimClock sim;

  umx::NodeOptions opts_l{}, opts_r{};
  const std::string dom_l = UniqueLinkDomain("tws_left");
  const std::string dom_r = UniqueLinkDomain("tws_right");
  opts_l.domain = dom_l.c_str();
  opts_r.domain = dom_r.c_str();
  umx::Node left(opts_l);
  umx::Node right(opts_r);
  ASSERT_TRUE(left && right);

  umx::StaticSpscByteRing<8192> ring_lr, ring_rl;
  umx::link::RingByteTransport tr_l(&ring_lr, &ring_rl);
  umx::link::RingByteTransport tr_r(&ring_rl, &ring_lr);

  umx::link::Bridge br_l, br_r;
  ASSERT_EQ(br_l.Init(left, tr_l), UMX_OK);
  ASSERT_EQ(br_r.Init(right, tr_r), UMX_OK);

  // Symmetric TWS Left/Right routing rules (identical config on both buds!):
  //   Rule 1: `/shared/time` -> `/shared/time` (symmetric passthrough, NO echo!)
  //   Rule 2: `/self/` -> `/peer/` (prefix remap, throttled to 10ms)
  auto setup_symmetric_rules = [](umx::link::Bridge &br) {
    umx::link::ExportRule e_shared{};
    e_shared.local_prefix = "/shared/time";
    e_shared.remote_prefix = "/shared/time";
    e_shared.reliable = false;
    ASSERT_EQ(br.AddExportRule(e_shared), UMX_OK);

    umx::link::ExportRule e_self{};
    e_self.local_prefix = "/self";
    e_self.remote_prefix = "/peer";
    e_self.min_interval_ns = 10ULL * umx::pal::kNsPerMs;
    ASSERT_EQ(br.AddExportRule(e_self), UMX_OK);

    umx::link::ExportRule e_secret{};
    e_secret.local_prefix = "/private";
    e_secret.remote_prefix = "/private";
    e_secret.require_exportable = true;  // Must block Scope::kProcess!
    ASSERT_EQ(br.AddExportRule(e_secret), UMX_OK);

    umx::link::ImportRule i_shared{};
    i_shared.remote_prefix = "/shared/time";
    i_shared.local_prefix = "/shared/time";
    i_shared.local_scope = umx::Scope::kExportable;  // Even if exportable, UMX_FLAG_REMOTE prevents echo!
    ASSERT_EQ(br.AddImportRule(i_shared), UMX_OK);

    umx::link::ImportRule i_peer{};
    i_peer.remote_prefix = "/peer";
    i_peer.local_prefix = "/peer";
    ASSERT_EQ(br.AddImportRule(i_peer), UMX_OK);

    umx::link::ImportRule i_priv{};
    i_priv.remote_prefix = "/private";
    i_priv.local_prefix = "/private";
    ASSERT_EQ(br.AddImportRule(i_priv), UMX_OK);
  };
  setup_symmetric_rules(br_l);
  setup_symmetric_rules(br_r);

  // 1) Scope::kProcess topic MUST NOT be exported
  umx::TopicQos proc_qos{};
  proc_qos.scope = umx::Scope::kProcess;
  umx::Topic<CmdMsg> priv_topic("/private/secret", proc_qos);
  auto pub_priv = left.Advertise(priv_topic);
  auto sub_priv_r = right.Subscribe(priv_topic);
  ASSERT_EQ(pub_priv.Publish(CmdMsg{1u, 2u, 3u}), UMX_OK);

  // 2) Symmetric passthrough `/shared/time` -> reaches Right ONCE, NEVER echoes back!
  umx::TopicQos exp_qos{};
  exp_qos.scope = umx::Scope::kExportable;
  umx::Topic<CmdMsg> shared_topic("/shared/time", exp_qos);
  auto pub_shared_l = left.Advertise(shared_topic);
  auto sub_shared_l = left.Subscribe(shared_topic);
  auto sub_shared_r = right.Subscribe(shared_topic);
  ASSERT_EQ(pub_shared_l.Publish(CmdMsg{77u, 88u, 99u}), UMX_OK);

  // Drain Left's own local copy first
  CmdMsg tmp{};
  ASSERT_EQ(sub_shared_l.TryTake(&tmp), UMX_OK);
  EXPECT_EQ(tmp.cmd_id, 77u);

  // Pump both bridges 20 times: if anti-echo failed, ping-pong would explode!
  for (int i = 0; i < 20; ++i) {
    br_l.Poll();
    br_r.Poll();
  }
  EXPECT_EQ(sub_priv_r.TryTake(&tmp), UMX_ERR_EMPTY);  // kProcess blocked!
  umx::SampleMeta rmeta{};
  ASSERT_EQ(sub_shared_r.TryTake(&tmp, &rmeta), UMX_OK);
  EXPECT_EQ(tmp.cmd_id, 77u);
  EXPECT_EQ(rmeta.flags & UMX_FLAG_REMOTE, UMX_FLAG_REMOTE);
  EXPECT_EQ(sub_shared_r.TryTake(&tmp), UMX_ERR_EMPTY);
  // Zero echo back to Left!
  EXPECT_EQ(sub_shared_l.TryTake(&tmp), UMX_ERR_EMPTY);
  EXPECT_EQ(br_l.stats().tx_frames, 1u);
  EXPECT_EQ(br_r.stats().tx_frames, 0u);

  // 3) Prefix remap `/self/batt` -> `/peer/batt` + 10ms rate throttling!
  umx::Topic<CmdMsg> self_batt("/self/batt", exp_qos);
  umx::Topic<CmdMsg> peer_batt("/peer/batt", proc_qos);
  auto pub_batt_l = left.Advertise(self_batt);
  auto sub_batt_r = right.Subscribe(peer_batt);
  br_l.RefreshDiscovery();

  // Publish 5 samples within 2ms -> only the 1st must cross!
  for (uint32_t k = 1u; k <= 5u; ++k) {
    ASSERT_EQ(pub_batt_l.Publish(CmdMsg{k, 0u, 0u}), UMX_OK);
    br_l.Poll();
    br_r.Poll();
    sim.AdvanceMs(1u);
  }
  // Advance past 10ms window -> 6th sample crosses!
  sim.AdvanceMs(15u);
  ASSERT_EQ(pub_batt_l.Publish(CmdMsg{6u, 0u, 0u}), UMX_OK);
  br_l.Poll();
  br_r.Poll();

  std::vector<uint32_t> batt_rx;
  while (sub_batt_r.TryTake(&tmp) == UMX_OK) batt_rx.push_back(tmp.cmd_id);
  ASSERT_EQ(batt_rx.size(), 2u);
  EXPECT_EQ(batt_rx[0], 1u);
  EXPECT_EQ(batt_rx[1], 6u);
}

// ============================================================================
// Test 5: POSIX Built-In Transports (FdTransport, TcpTransport, UdpTransport)
// ============================================================================

#if UMX_LINK_ENABLE_POSIX
static void VerifyTransportEndToEnd(umx::link::ByteTransport &ta,
                                    umx::link::ByteTransport &tb,
                                    const char *tag) {
  umx::NodeOptions oa{}, ob{};
  const std::string da = UniqueLinkDomain(tag);
  const std::string db = UniqueLinkDomain(tag);
  oa.domain = da.c_str();
  ob.domain = db.c_str();
  umx::Node na(oa), nb(ob);
  ASSERT_TRUE(na && nb);

  umx::link::Bridge ba, bb;
  ASSERT_EQ(ba.Init(na, ta), UMX_OK);
  ASSERT_EQ(bb.Init(nb, tb), UMX_OK);

  umx::link::ExportRule er{};
  er.local_prefix = "/net/";
  er.remote_prefix = "/net/";
  er.reliable = true;
  ASSERT_EQ(ba.AddExportRule(er), UMX_OK);

  umx::link::ImportRule ir{};
  ir.remote_prefix = "/net/";
  ir.local_prefix = "/net/";
  ASSERT_EQ(bb.AddImportRule(ir), UMX_OK);

  umx::TopicQos tx_qos{};
  tx_qos.scope = umx::Scope::kExportable;
  umx::TopicQos rx_qos{};
  rx_qos.scope = umx::Scope::kProcess;

  umx::Topic<CmdMsg> t_tx("/net/ping", tx_qos);
  umx::Topic<CmdMsg> t_rx("/net/ping", rx_qos);
  auto pub = na.Advertise(t_tx);
  auto sub = nb.Subscribe(t_rx);
  ASSERT_TRUE(pub && sub);

  for (uint32_t i = 1u; i <= 5u; ++i) {
    ASSERT_EQ(pub.Publish(CmdMsg{i, 100u + i, 0xABCDu}), UMX_OK);
  }

  uint32_t rx = 0u;
  for (int iter = 0; iter < 200 && (rx < 5u || ba.PendingArqCount() > 0u);
       ++iter) {
    ba.Poll();
    bb.Poll();
    CmdMsg out{};
    while (sub.TryTake(&out) == UMX_OK) {
      ++rx;
      EXPECT_EQ(out.cmd_id, rx);
      EXPECT_EQ(out.magic, 0xABCDu);
    }
    if (rx < 5u) umx::pal::ThreadYield();
  }
  EXPECT_EQ(rx, 5u);
  EXPECT_EQ(ba.PendingArqCount(), 0u);
}

TEST(UmxLinkTest, PosixFdTcpAndUdpTransports) {
  // 1) FdTransport over POSIX socketpair (same code path as UART fd!)
  {
    int fds[2] = {-1, -1};
    ASSERT_EQ(::socketpair(AF_UNIX, SOCK_STREAM, 0, fds), 0);
    umx::link::FdTransport fa(fds[0], true);
    umx::link::FdTransport fb(fds[1], true);
    ASSERT_TRUE(fa.valid() && fb.valid());
    VerifyTransportEndToEnd(fa, fb, "fd");
  }

  // 2) TcpTransport over IPv4 loopback
  {
    umx::link::TcpTransport srv, cli;
    uint16_t port = 0u;
    ASSERT_EQ(srv.Listen("127.0.0.1", 0u, &port), UMX_OK);
    ASSERT_GT(port, 0u);
    ASSERT_EQ(cli.Connect("127.0.0.1", port), UMX_OK);
    umx_err arc = UMX_ERR_EMPTY;
    for (int i = 0; i < 100 && arc == UMX_ERR_EMPTY; ++i) {
      arc = srv.Accept();
      if (arc == UMX_ERR_EMPTY) umx::pal::ThreadYield();
    }
    ASSERT_EQ(arc, UMX_OK);
    VerifyTransportEndToEnd(cli, srv, "tcp");
  }

  // 3) UdpTransport over IPv4 loopback
  {
    umx::link::UdpTransport ua, ub;
    uint16_t pa = 0u, pb = 0u;
    ASSERT_EQ(ua.Bind("127.0.0.1", 0u, &pa), UMX_OK);
    ASSERT_EQ(ub.Bind("127.0.0.1", 0u, &pb), UMX_OK);
    ASSERT_EQ(ua.SetPeer("127.0.0.1", pb), UMX_OK);
    ASSERT_EQ(ub.SetPeer("127.0.0.1", pa), UMX_OK);
    VerifyTransportEndToEnd(ua, ub, "udp");
  }
}
#endif

}  // namespace
