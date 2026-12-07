/**
 * @file bridge.h
 * Zero-thread, zero-OS cross-physical-link UMX Bridge (`umx::link::Bridge`).
 *
 * Bridges local UMX topics across UART / SPI / TCP / UDP `ByteTransport`s with:
 *   - COBS (`0x00`) framing + CRC-32C integrity & instant resync on UART loss
 *   - Dual delivery: Best-Effort (`rx_seq_gaps`) + optional per-route ARQ
 *     (`DATA` + `ACK` + RTO retransmit + 64-seq sliding dedup)
 *   - `Scope::kExportable` guard + `UMX_FLAG_REMOTE` anti-echo protection
 *   - Prefix Mount/Remap (including symmetric passthrough) & `min_interval_ns`
 *     per-topic rate throttling
 *   - Zero implicit background threads (driven via `Poll()`).
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <umx/node.h>
#include <umx/spsc_byte_ring.h>
#include <umx/types.h>
#include <umx_link/codec.h>
#include <umx_link/transport.h>
#include <umx_pal/pal.h>

namespace umx {
namespace link {

/// Live link diagnostic counters.
struct LinkStats {
  uint64_t tx_frames{0};
  uint64_t tx_bytes{0};
  uint64_t tx_drops{0};
  uint64_t tx_retransmits{0};
  uint64_t tx_acks{0};
  uint64_t rx_frames{0};
  uint64_t rx_bytes{0};
  uint64_t rx_crc_errors{0};
  uint64_t rx_cobs_errors{0};
  uint64_t rx_oversize_errors{0};
  uint64_t rx_resyncs{0};
  uint64_t rx_seq_gaps{0};
  uint64_t rx_duplicates{0};
  uint64_t rx_acks{0};
  uint64_t rx_import_errors{0};
};

/// Rule governing which local topics are exported onto the physical link.
struct ExportRule {
  const char *local_prefix{"/"};   // Matches local topic prefix ("/" = all)
  const char *remote_prefix{""};   // Remap target ("" = symmetric passthrough)
  uint64_t min_interval_ns{0u};    // Per-topic rate limit (0 = unlimited)
  bool reliable{false};            // true = ARQ (DATA+ACK+retransmit+dedup)
  bool require_exportable{true};   // true = only Scope::kExportable topics
  ConsumePolicy consume{ConsumePolicy::kSequential};
};

/// Rule governing how incoming remote wire topics are imported into local Node.
struct ImportRule {
  const char *remote_prefix{"/"};  // Matches wire topic prefix ("/" = all)
  const char *local_prefix{""};    // Remap target ("" = symmetric passthrough)
  ChannelMode auto_create_mode{ChannelMode::kInline};
  uint32_t queue_depth{16u};
  uint32_t arena_bytes{16384u};
  OverflowPolicy overflow{OverflowPolicy::kOverwriteOldest};
  Durability durability{Durability::kVolatile};
  Scope local_scope{Scope::kProcess};
};

/// Bridge configuration & static/bounded resource budgets.
struct BridgeOptions {
#if defined(UMX_ENABLE_SHM) && UMX_ENABLE_SHM
  uint32_t max_frame_payload{8192u};
  uint32_t tx_ring_bytes{32768u};
  uint32_t arq_window_size{8u};
  uint32_t max_rules{16u};
  uint32_t max_endpoints{32u};
#else
  uint32_t max_frame_payload{512u};
  uint32_t tx_ring_bytes{2048u};
  uint32_t arq_window_size{4u};
  uint32_t max_rules{8u};
  uint32_t max_endpoints{8u};
#endif
  uint64_t arq_rto_ns{20ULL * pal::kNsPerMs};  // ARQ retransmit timeout
  uint32_t arq_max_retries{20u};               // 0 = unlimited retries
  uint64_t discovery_interval_ns{50ULL * pal::kNsPerMs};
};

/// Utility: remap `src_path` from `from_prefix` to `to_prefix`.
/// Returns true if `src_path` matched `from_prefix` and remapped result fits in `out`.
bool RemapTopicPath(const char *src_path, const char *from_prefix,
                    const char *to_prefix, char *out, size_t out_cap) noexcept;

/// Zero-thread UMX cross-link Bridge.
class Bridge {
 public:
  Bridge() noexcept = default;
  ~Bridge() noexcept { Close(); }

  Bridge(const Bridge &) = delete;
  Bridge &operator=(const Bridge &) = delete;

  umx_err Init(Node &node, ByteTransport &transport,
               const BridgeOptions &opts = BridgeOptions{}) noexcept;
  void Close() noexcept;

  bool valid() const noexcept { return initialized_; }
  explicit operator bool() const noexcept { return valid(); }

  umx_err AddExportRule(const ExportRule &rule) noexcept;
  umx_err AddImportRule(const ImportRule &rule) noexcept;

  /// Explicitly force topic discovery scan on next/current poll.
  void RefreshDiscovery() noexcept;

  /// Drive one non-blocking bridge iteration:
  ///   1. Flush TX byte ring -> ByteTransport::Write
  ///   2. Drain ByteTransport::Read -> COBS/CRC -> ACK/Import into local Node
  ///   3. Retransmit timed-out ARQ frames
  ///   4. Discover matching export topics & transmit new local samples
  /// Returns total frames sent + received during this call.
  uint32_t Poll() noexcept;

  const LinkStats &stats() const noexcept { return stats_; }
  void ResetStats() noexcept { stats_ = LinkStats{}; }

  uint32_t PendingArqCount() const noexcept;
  size_t PendingTxBytes() const noexcept { return tx_ring_.ReadableBytes(); }

 private:
  struct StoredExportRule {
    char local_prefix[kLinkMaxTopicLen + 1u];
    char remote_prefix[kLinkMaxTopicLen + 1u];
    uint64_t min_interval_ns;
    bool reliable;
    bool require_exportable;
    ConsumePolicy consume;
  };

  struct StoredImportRule {
    char remote_prefix[kLinkMaxTopicLen + 1u];
    char local_prefix[kLinkMaxTopicLen + 1u];
    ChannelMode auto_create_mode;
    uint32_t queue_depth;
    uint32_t arena_bytes;
    OverflowPolicy overflow;
    Durability durability;
    Scope local_scope;
  };

  struct ExportEndpoint {
    bool active{false};
    char local_topic[kLinkMaxTopicLen + 1u];
    char remote_topic[kLinkMaxTopicLen + 1u];
    uint32_t rule_idx{0u};
    uint64_t last_sent_ns{0u};
    RawSubscriber sub{};
  };

  struct ImportEndpoint {
    bool active{false};
    char local_topic[kLinkMaxTopicLen + 1u];
    RawPublisher pub{};
  };

  struct ArqSlot {
    bool active{false};
    uint32_t seq{0u};
    uint32_t wire_len{0u};
    uint32_t retries{0u};
    uint64_t last_tx_ns{0u};
    uint8_t *wire_buf{nullptr};
  };

  void FlushTx() noexcept;
  uint32_t DrainRx() noexcept;
  void ProcessCobsBlock(const uint8_t *block, size_t len) noexcept;
  bool HandleDecodedFrame(const DecodedFrame &frame) noexcept;
  void HandleAckFrame(uint32_t ack_seq) noexcept;
  bool CheckAndRecordReliableSeq(uint32_t seq) noexcept;
  void CheckBestEffortSeq(uint32_t seq) noexcept;
  void SendAck(uint32_t ack_seq) noexcept;
  bool EnqueueWireBytes(const uint8_t *wire, size_t wire_len) noexcept;
  void ProcessArqTimeouts(uint64_t now_ns) noexcept;
  void DiscoverExports(uint64_t now_ns) noexcept;
  uint32_t PollExports(uint64_t now_ns) noexcept;
  ArqSlot *FindFreeArqSlot() noexcept;
  ImportEndpoint *FindOrCreateImportEndpoint(
      const char *local_topic, const StoredImportRule &rule,
      const LinkFrameHeader &hdr) noexcept;

  static bool DiscoveryCb(const TopicInfo *info, void *ctx) noexcept;

  bool initialized_{false};
  Node *node_{nullptr};
  ByteTransport *transport_{nullptr};
  BridgeOptions opts_{};
  LinkStats stats_{};

  // Pre-allocated flat buffers (zero per-frame heap!)
  uint8_t *tx_ring_storage_{nullptr};
  SpscByteRing tx_ring_{};
  uint8_t *rx_cobs_buf_{nullptr};
  size_t rx_cobs_cap_{0u};
  size_t rx_cobs_pos_{0u};
  bool rx_oversize_{false};
  uint8_t *raw_scratch_{nullptr};
  size_t raw_scratch_cap_{0u};
  uint8_t *wire_scratch_{nullptr};
  size_t wire_scratch_cap_{0u};
  uint8_t *sample_scratch_{nullptr};
  size_t sample_scratch_cap_{0u};

  StoredExportRule *export_rules_{nullptr};
  uint32_t export_rule_count_{0u};
  StoredImportRule *import_rules_{nullptr};
  uint32_t import_rule_count_{0u};

  ExportEndpoint *export_eps_{nullptr};
  ImportEndpoint *import_eps_{nullptr};
  ArqSlot *arq_slots_{nullptr};

  uint32_t tx_be_seq_{0u};
  uint32_t tx_rel_seq_{0u};
  bool rx_be_init_{false};
  uint32_t rx_be_expected_seq_{0u};
  bool rx_rel_init_{false};
  uint32_t rx_rel_high_seq_{0u};
  uint64_t rx_rel_window_mask_{0u};

  uint64_t last_discovery_ns_{0u};
  bool force_discovery_{true};
};

}  // namespace link
}  // namespace umx
