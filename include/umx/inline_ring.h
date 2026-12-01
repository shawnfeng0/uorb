/**
 * @file inline_ring.h
 * Fixed-size lock-free channel ring operating over any contiguous RegionView
 * (StaticRegion, HeapRegion, or cross-process ShmRegion).
 *
 * Features:
 *   - 128B-isolated Immutable Contract Header + Dynamic Hot Header
 *   - 32B per-slot atomic envelope + aligned payload words (TSan-clean & Cortex-M3 safe)
 *   - Ping-pong physical slot buffering (physical_slots = 2 * queue_depth for OverwriteOldest)
 *   - OverwriteOldest (wait-free writer) & RejectNew (backpressure UMX_ERR_FULL)
 *   - Zero-copy writer Loan / Send / Discard RAII support
 *   - Crash-resilient lock-free reader with epoch auto-reconnect & dropped_count
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <umx/channel_header.h>
#include <umx/region.h>
#include <umx/types.h>
#include <umx/wake.h>

namespace umx {

struct InlineRingConfig {
  uint32_t type_hash{0};
  uint32_t payload_size{0};
  uint32_t payload_align{8};
  uint32_t queue_depth{4};  // Rounded up to power of 2 in [1, 65536]
  OverflowPolicy overflow{OverflowPolicy::kOverwriteOldest};
  Durability durability{Durability::kTransientLocal};
  Scope scope{Scope::kMachine};
  Encoding encoding{Encoding::kRawPod};
};

class InlineWriter;
class InlineReader;

/// Validated view over a formatted InlineRing memory region.
class InlineRing {
 public:
  InlineRing() noexcept = default;

  /// Compute exact byte size required for a region hosting `cfg` (0 if invalid).
  static size_t RequiredBytes(const InlineRingConfig &cfg) noexcept;

  /// Initialize a fresh region (or recover an abandoned SHM region when
  /// `was_abandoned == true`, incrementing `epoch` while preserving matching contract).
  umx_err Init(RegionView region, const InlineRingConfig &cfg,
               bool was_abandoned = false) noexcept;

  /// Attach to an already-initialized region with zero-trust contract & bounds verification.
  umx_err Attach(RegionView region, const InlineRingConfig &expected_cfg) noexcept;

  bool valid() const noexcept { return contract_ != nullptr && hot_ != nullptr; }
  explicit operator bool() const noexcept { return valid(); }

  const ChannelContractHeader *contract() const noexcept { return contract_; }
  ChannelHotHeader *hot() const noexcept { return hot_; }
  uint8_t *base() const noexcept { return base_; }

  uint32_t SubscriberCount() const noexcept {
    return hot_ ? hot_->active_subs.load(std::memory_order_acquire) : 0u;
  }
  uint32_t PublisherCount() const noexcept {
    return hot_ ? hot_->active_pubs.load(std::memory_order_acquire) : 0u;
  }
  uint32_t Epoch() const noexcept {
    return hot_ ? hot_->epoch.load(std::memory_order_acquire) : 0u;
  }

 private:
  friend class InlineWriter;
  friend class InlineReader;

  uint8_t *SlotPtr(uint32_t phys_idx) const noexcept {
    return base_ + contract_->ring_offset +
           static_cast<size_t>(phys_idx) * contract_->slot_stride;
  }

  uint8_t *base_{nullptr};
  size_t size_{0};
  const ChannelContractHeader *contract_{nullptr};
  ChannelHotHeader *hot_{nullptr};
};

/// RAII handle for in-place zero-copy slot construction on an InlineWriter.
/// Automatically discards the claimed slot on scope exit if Send() was not called.
class InlineLoan {
 public:
  InlineLoan() noexcept = default;
  ~InlineLoan() noexcept { Discard(); }

  InlineLoan(const InlineLoan &) = delete;
  InlineLoan &operator=(const InlineLoan &) = delete;

  InlineLoan(InlineLoan &&other) noexcept;
  InlineLoan &operator=(InlineLoan &&other) noexcept;

  bool valid() const noexcept { return payload_ != nullptr; }
  explicit operator bool() const noexcept { return valid(); }

  void *data() noexcept { return payload_; }
  const void *data() const noexcept { return payload_; }
  uint32_t capacity() const noexcept { return payload_size_; }
  uint32_t seq() const noexcept { return seq_; }

  umx_err Send(uint64_t stamp_ns = 0, uint16_t flags = 0) noexcept;
  void Discard() noexcept;

 private:
  friend class InlineWriter;

  InlineRing *ring_{nullptr};
  uint8_t *slot_ptr_{nullptr};
  void *payload_{nullptr};
  uint32_t payload_size_{0};
  uint32_t seq_{0};
  uint32_t source_id_{0};
};

/// Publisher endpoint attached to an InlineRing.
class InlineWriter {
 public:
  InlineWriter() noexcept = default;
  ~InlineWriter() noexcept { Close(); }

  InlineWriter(const InlineWriter &) = delete;
  InlineWriter &operator=(const InlineWriter &) = delete;

  InlineWriter(InlineWriter &&other) noexcept;
  InlineWriter &operator=(InlineWriter &&other) noexcept;

  umx_err Bind(const InlineRing &ring, uint32_t source_id = 0) noexcept;
  void Close() noexcept;

  bool valid() const noexcept { return ring_.valid(); }
  explicit operator bool() const noexcept { return valid(); }

  /// Copy `data` (of length `contract()->payload_size`) into the next ring slot.
  umx_err Publish(const void *data, uint64_t stamp_ns = 0,
                  uint16_t flags = 0) noexcept;

  /// Claim a slot for zero-copy in-place construction (best for single-writer SPSC/SPMC).
  umx_err Loan(InlineLoan *out_loan) noexcept;

  uint32_t SubscriberCount() const noexcept { return ring_.SubscriberCount(); }

 private:
  umx_err ClaimNextSeq(uint32_t *out_seq) noexcept;
  uint32_t RefreshMinReaderSeq(uint32_t fallback_floor) const noexcept;

  InlineRing ring_{};
  uint32_t source_id_{0};
  uint32_t writer_pid_{0};
  uint32_t cached_min_seq_{0};
  bool registered_{false};
};

/// Subscriber endpoint attached to an InlineRing (100% lock-free read path).
class InlineReader {
 public:
  InlineReader() noexcept = default;
  ~InlineReader() noexcept { Close(); }

  InlineReader(const InlineReader &) = delete;
  InlineReader &operator=(const InlineReader &) = delete;

  InlineReader(InlineReader &&other) noexcept;
  InlineReader &operator=(InlineReader &&other) noexcept;

  umx_err Bind(const InlineRing &ring,
               ConsumePolicy policy = ConsumePolicy::kSequential) noexcept;
  void Close() noexcept;

  bool valid() const noexcept { return ring_.valid(); }
  explicit operator bool() const noexcept { return valid(); }

  /// Non-blocking check whether at least one unread committed sample is ready.
  bool HasData() const noexcept;

  /// Block until unread data arrives, `timeout_ns` expires, or interrupted by
  /// signal (`EINTR`) / `*cancel == true` (`timeout_ns < 0` waits indefinitely).
  umx_err WaitForData(int64_t timeout_ns,
                      const std::atomic<bool> *cancel = nullptr) const noexcept;

  /// Build a WaitChannelItem for multi-channel single-thread WaitAnyChannel().
  WaitChannelItem MakeWaitItem() const noexcept;

  /// Non-blocking lock-free read into `dst` (must hold `contract()->payload_size` bytes).
  /// Returns UMX_OK on success, UMX_ERR_EMPTY if no new sample is ready.
  umx_err TryTake(void *dst, SampleMeta *meta_out = nullptr) noexcept;

  uint64_t dropped_count() const noexcept { return dropped_count_; }
  uint32_t next_seq() const noexcept { return next_seq_; }

 private:
  void SyncCursorForCurrentEpoch() noexcept;
  void PublishReaderCursor() noexcept;

  InlineRing ring_{};
  ConsumePolicy policy_{ConsumePolicy::kSequential};
  uint32_t epoch_{0};
  uint32_t next_seq_{0};
  uint64_t dropped_count_{0};
  uint32_t reader_pid_{0};
  int8_t cursor_slot_{-1};
  bool registered_{false};
  bool has_stall_timer_{false};
  uint32_t stalled_seq_{0};
  uint64_t stall_since_ns_{0};
};

}  // namespace umx
