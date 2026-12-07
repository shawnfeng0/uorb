/**
 * @file frame_pool.h
 * Mode C: Fixed-size large-frame zero-copy non-blocking channel (FramePool /
 * SnapshotPool) operating over any contiguous RegionView (StaticRegion,
 * HeapRegion, or cross-process ShmRegion).
 *
 * Designed for multi-megabyte raw image frames (720p/1080p/4K RGB/NV12) and
 * sensor snapshots where slow consumers (e.g. AI inference holding a frame for
 * 500 ms) must NEVER block the publisher or fast consumers (preview / encoder).
 *
 * Key architecture (inspired by zeroring::LatestBuffer & ChunkPool):
 *   - N fixed-size 64B-aligned frame slots (Pigeonhole: N >= MaxPinned + 2
 *     guarantees wait-free publisher progress with zero head-of-line blocking)
 *   - Publisher skips any slot with active reader leases (`readers > 0`) and
 *     recycles the oldest unpinned slot (protecting the latest committed frame)
 *   - 32-bit atomics only (Cortex-M3 / ARMv7-M safe)
 *   - HeldTable per-endpoint lease tracking with deterministic SHM SIGKILL recovery
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <umx/channel_header.h>
#include <umx/region.h>
#include <umx/types.h>
#include <umx/wake.h>

namespace umx {

constexpr size_t kMaxFramePoolSubscribers = 16u;
constexpr size_t kMaxHeldFramesPerSubscriber = 8u;
constexpr uint32_t kMaxFramePoolSlots = 256u;

struct FramePoolConfig {
  uint32_t type_hash{0u};
  uint32_t frame_bytes{0u};          // Fixed max byte size per frame (required > 0)
  uint32_t slot_count{4u};           // Number of frame slots in [2, 256]; >= MaxPinned + 2
  uint32_t payload_align{64u};       // Power of 2 in [8, 128]; default 64B for SIMD/DMA
  uint32_t max_subscribers{8u};      // HeldTable slots in [1, 16]
  Durability durability{Durability::kTransientLocal};
  Scope scope{Scope::kMachine};
  Encoding encoding{Encoding::kRawBytes};
};

/// Region 3: FramePool Header (Offset 256, exactly 128 bytes, 32-bit atomics).
struct alignas(128) FramePoolHeader {
  uint32_t frame_bytes;          // +0:  user frame payload capacity
  uint32_t frame_stride;         // +4:  aligned byte stride per frame slot
  uint32_t slot_count;           // +8:  number of frame buffers in [2, 256]
  uint32_t seq_ring_size;        // +12: power-of-2 seq->slot index table size
  uint32_t seq_ring_mask;        // +16: seq_ring_size - 1
  uint32_t seq_ring_offset;      // +20: byte offset from base to SeqIndexEntry[0]
  uint32_t held_offset;          // +24: byte offset from base to FrameHeldEndpoint[0]
  uint32_t held_slots;           // +28: number of FrameHeldEndpoint slots
  uint8_t reserved_pad[96];      // +32..127
};

static_assert(sizeof(FramePoolHeader) == 128,
              "FramePoolHeader must be exactly 128 bytes");

class FramePoolWriter;
class FramePoolReader;
class FramePoolLoan;
class FramePoolView;

/// Validated view over a formatted FramePool memory region.
class FramePool {
 public:
  FramePool() noexcept = default;

  static size_t RequiredBytes(const FramePoolConfig &cfg) noexcept;

  umx_err Init(RegionView region, const FramePoolConfig &cfg,
               bool was_abandoned = false) noexcept;

  umx_err Attach(RegionView region, const FramePoolConfig &expected_cfg) noexcept;

  bool valid() const noexcept {
    return contract_ != nullptr && hot_ != nullptr && pool_ != nullptr;
  }
  explicit operator bool() const noexcept { return valid(); }

  const ChannelContractHeader *contract() const noexcept { return contract_; }
  ChannelHotHeader *hot() const noexcept { return hot_; }
  FramePoolHeader *pool() const noexcept { return pool_; }
  uint8_t *base() const noexcept { return base_; }

  uint32_t FrameBytes() const noexcept { return pool_ ? pool_->frame_bytes : 0u; }
  uint32_t SlotCount() const noexcept { return pool_ ? pool_->slot_count : 0u; }
  uint32_t SubscriberCount() const noexcept {
    return hot_ ? hot_->active_subs.load(std::memory_order_acquire) : 0u;
  }
  uint32_t PublisherCount() const noexcept {
    return hot_ ? hot_->active_pubs.load(std::memory_order_acquire) : 0u;
  }
  uint32_t Epoch() const noexcept {
    return hot_ ? hot_->epoch.load(std::memory_order_acquire) : 0u;
  }

  /// Reclaim leaked frame views owned by dead remote OS processes (`ESRCH`).
  uint32_t ReclaimStaleEndpoints() noexcept;

  /// Explicitly reclaim all frame views owned by `dead_owner_id`.
  uint32_t ReclaimOwner(uint32_t dead_owner_id) noexcept;

 private:
  friend class FramePoolWriter;
  friend class FramePoolReader;
  friend class FramePoolLoan;
  friend class FramePoolView;

  uint8_t *DescPtr(uint32_t slot_idx) const noexcept;
  uint8_t *SeqEntryPtr(uint32_t ring_idx) const noexcept;
  uint8_t *HeldPtr(uint32_t ep_idx) const noexcept;
  uint8_t *FrameDataPtr(uint32_t slot_idx) const noexcept {
    return base_ + static_cast<size_t>(contract_->pool_offset) +
           static_cast<size_t>(slot_idx) * pool_->frame_stride;
  }

  uint8_t *base_{nullptr};
  size_t size_{0};
  const ChannelContractHeader *contract_{nullptr};
  ChannelHotHeader *hot_{nullptr};
  FramePoolHeader *pool_{nullptr};
};

/// Move-only RAII writer loan pointing directly into a 64B-aligned frame buffer.
/// Automatically returns the slot to Free on destruction if Send() was not called.
class FramePoolLoan {
 public:
  FramePoolLoan() noexcept = default;
  ~FramePoolLoan() noexcept { Discard(); }

  FramePoolLoan(const FramePoolLoan &) = delete;
  FramePoolLoan &operator=(const FramePoolLoan &) = delete;

  FramePoolLoan(FramePoolLoan &&other) noexcept;
  FramePoolLoan &operator=(FramePoolLoan &&other) noexcept;

  bool valid() const noexcept { return payload_ != nullptr; }
  explicit operator bool() const noexcept { return valid(); }

  void *data() noexcept { return payload_; }
  const void *data() const noexcept { return payload_; }
  uint8_t *bytes() noexcept { return static_cast<uint8_t *>(payload_); }
  uint32_t capacity() const noexcept { return capacity_; }
  uint32_t slot_index() const noexcept { return slot_idx_; }

  /// Publish `actual_len` bytes (<= capacity()).
  umx_err Send(uint32_t actual_len, uint64_t stamp_ns = 0u,
               uint16_t flags = 0u) noexcept;

  /// Convenience: publish the full `capacity()` frame bytes.
  umx_err SendFull(uint64_t stamp_ns = 0u, uint16_t flags = 0u) noexcept {
    return Send(capacity_, stamp_ns, flags);
  }

  void Discard() noexcept;

 private:
  friend class FramePoolWriter;

  FramePool pool_{};
  void *payload_{nullptr};
  uint32_t capacity_{0u};
  uint32_t slot_idx_{0u};
  uint32_t gen16_{0u};
  uint32_t source_id_{0u};
};

/// Move-only RAII zero-copy read lease pointing directly into the shared frame slot.
/// Safe to outlive FramePoolReader; releases slot pin immediately on destruction.
class FramePoolView {
 public:
  FramePoolView() noexcept = default;
  ~FramePoolView() noexcept { Release(); }

  FramePoolView(const FramePoolView &) = delete;
  FramePoolView &operator=(const FramePoolView &) = delete;

  FramePoolView(FramePoolView &&other) noexcept;
  FramePoolView &operator=(FramePoolView &&other) noexcept;

  bool valid() const noexcept { return data_ != nullptr; }
  explicit operator bool() const noexcept { return valid(); }

  const void *data() const noexcept { return data_; }
  const uint8_t *bytes() const noexcept {
    return static_cast<const uint8_t *>(data_);
  }
  uint32_t size() const noexcept { return meta_.payload_len; }
  uint32_t slot_index() const noexcept { return slot_idx_; }
  const SampleMeta &meta() const noexcept { return meta_; }

  void Release() noexcept;

 private:
  friend class FramePoolReader;

  FramePool pool_{};
  const void *data_{nullptr};
  SampleMeta meta_{};
  uint32_t slot_idx_{0u};
  uint32_t held_token_{0u};
  int8_t ep_slot_{-1};
  int8_t held_idx_{-1};
};

/// Publisher endpoint attached to a FramePool.
class FramePoolWriter {
 public:
  FramePoolWriter() noexcept = default;
  ~FramePoolWriter() noexcept { Close(); }

  FramePoolWriter(const FramePoolWriter &) = delete;
  FramePoolWriter &operator=(const FramePoolWriter &) = delete;

  FramePoolWriter(FramePoolWriter &&other) noexcept;
  FramePoolWriter &operator=(FramePoolWriter &&other) noexcept;

  umx_err Bind(const FramePool &pool, uint32_t source_id = 0u) noexcept;
  void Close() noexcept;

  bool valid() const noexcept { return pool_.valid(); }
  explicit operator bool() const noexcept { return valid(); }

  /// Claim an unpinned frame buffer for zero-copy in-place writing (wait-free
  /// skip of reader-pinned slots). Returns UMX_ERR_BUSY only if all slots are
  /// simultaneously pinned by live readers or concurrent writers.
  umx_err LoanFrame(FramePoolLoan *out_loan) noexcept;

  /// Convenience: LoanFrame + memcpy + Send(len).
  umx_err Publish(const void *data, uint32_t len, uint64_t stamp_ns = 0u,
                  uint16_t flags = 0u) noexcept;

  uint32_t SubscriberCount() const noexcept { return pool_.SubscriberCount(); }

 private:
  FramePool pool_{};
  uint32_t source_id_{0u};
  uint32_t writer_pid_{0u};
  bool registered_{false};
};

/// Subscriber endpoint attached to a FramePool (1-writer N-reader zero-copy).
class FramePoolReader {
 public:
  FramePoolReader() noexcept = default;
  ~FramePoolReader() noexcept { Close(); }

  FramePoolReader(const FramePoolReader &) = delete;
  FramePoolReader &operator=(const FramePoolReader &) = delete;

  FramePoolReader(FramePoolReader &&other) noexcept;
  FramePoolReader &operator=(FramePoolReader &&other) noexcept;

  umx_err Bind(const FramePool &pool,
               ConsumePolicy policy = ConsumePolicy::kSequential,
               uint32_t owner_id = 0u) noexcept;
  void Close() noexcept;

  bool valid() const noexcept { return pool_.valid(); }
  explicit operator bool() const noexcept { return valid(); }

  bool HasData() const noexcept;

  umx_err WaitForData(int64_t timeout_ns,
                      const std::atomic<bool> *cancel = nullptr) const noexcept;

  WaitChannelItem MakeWaitItem() const noexcept;

  /// Acquire a zero-copy FramePoolView pinned against overwrite until released.
  umx_err TryTakeView(FramePoolView *out_view) noexcept;

  uint64_t dropped_count() const noexcept { return dropped_count_; }
  uint32_t next_seq() const noexcept { return next_seq_; }

 private:
  void SyncCursorForCurrentEpoch() noexcept;

  FramePool pool_{};
  ConsumePolicy policy_{ConsumePolicy::kSequential};
  uint32_t epoch_{0u};
  uint32_t next_seq_{0u};
  uint64_t dropped_count_{0u};
  uint32_t owner_id_{0u};
  int8_t ep_slot_{-1};
  bool registered_{false};
};

}  // namespace umx
