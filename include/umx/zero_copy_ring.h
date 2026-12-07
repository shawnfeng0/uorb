/**
 * @file zero_copy_ring.h
 * Zero-hole variable-length & large-payload zero-copy channel operating over
 * any contiguous RegionView (StaticRegion, HeapRegion, or ShmRegion).
 *
 * Architecture:
 *   - 128B Immutable Contract Header + 128B Dynamic Hot Header + 128B Arena Header
 *   - 64B Descriptor Ring + Per-Endpoint HeldTable + Contiguous Circular Byte Arena
 *   - Single 32-bit packed CAS `(head_granule_19b << 13) | prod_seq_13b` (Cortex-M3 safe)
 *   - Shrink-on-Send rewinds unused reservation tail in O(1) (zero internal holes)
 *   - 1-writer N-reader zero-copy RAII SampleView with HeldTable SIGKILL reclamation
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <umx/channel_header.h>
#include <umx/region.h>
#include <umx/types.h>
#include <umx/wake.h>

namespace umx {

constexpr size_t kMaxZeroCopySubscribers = 16u;
constexpr size_t kMaxHeldViewsPerSubscriber = 8u;

struct ZeroCopyRingConfig {
  uint32_t type_hash{0};
  uint32_t max_payload_size{0};     // 0 => up to arena_bytes / 2
  uint32_t payload_align{64};       // Power of 2 in [4, 128]; 64B for SIMD/DMA
  uint32_t queue_depth{8};          // Logical descriptor depth, pow2 in [2, 2048]
  size_t arena_bytes{65536};        // Contiguous byte pool size, pow2 in [64, 1GiB]
  uint32_t max_subscribers{8};      // HeldTable endpoint slots in [1, 16]
  OverflowPolicy overflow{OverflowPolicy::kOverwriteOldest};
  Durability durability{Durability::kTransientLocal};
  Scope scope{Scope::kMachine};
  Encoding encoding{Encoding::kRawBytes};
  RetentionPolicy retention{RetentionPolicy::kDefault};
  uint32_t max_tracked_consumers{0};  // 0 => default (16 SHM / 8 MCU), max 16
};

/// Region 3: ZeroCopy Arena Header (Offset 256, 128 bytes, 32-bit atomics).
struct alignas(128) ZeroCopyArenaHeader {
  uint32_t arena_bytes;                   // +0:  power-of-2 byte capacity of arena
  uint32_t granule_bytes;                 // +4:  power-of-2 allocation unit in bytes
  uint32_t granule_shift;                 // +8:  log2(granule_bytes)
  uint32_t arena_granules;                // +12: arena_bytes >> granule_shift (<= 2^18)
  uint32_t held_offset;                   // +16: byte offset from base to HeldTable
  uint32_t held_slots;                    // +20: number of HeldEndpointSlot entries
  uint32_t desc_mask;                     // +24: physical_slots - 1
  uint32_t max_payload_bytes;             // +28: max single payload bytes (<= arena_bytes/2)
  std::atomic<uint32_t> prod_state;       // +32: (head_granule_19b << 13) | prod_seq_13b
  std::atomic<uint32_t> release_seq13;    // +36: oldest un-reclaimed 13-bit slot index
  std::atomic<uint32_t> tail_granules;    // +40: reclaimed granule counter (mod 2^19)
  std::atomic<uint32_t> oldest_ring_seq;  // +44: oldest 30-bit seq still live in ring
  uint8_t reserved_pad[80];               // +48..127: pad to 128B cache-line boundary
};

static_assert(sizeof(ZeroCopyArenaHeader) == 128,
              "ZeroCopyArenaHeader must be exactly 128 bytes");

class ZeroCopyWriter;
class ZeroCopyReader;
class ZeroCopyLoan;
class SampleView;

/// Validated view over a formatted ZeroCopyRing memory region.
class ZeroCopyRing {
 public:
  ZeroCopyRing() noexcept = default;

  /// Compute exact byte size required for a region hosting `cfg` (0 if invalid).
  static size_t RequiredBytes(const ZeroCopyRingConfig &cfg) noexcept;

  /// Initialize a fresh region (or recover an abandoned SHM region when
  /// `was_abandoned == true`, incrementing `epoch`).
  umx_err Init(RegionView region, const ZeroCopyRingConfig &cfg,
               bool was_abandoned = false) noexcept;

  /// Attach to an existing region with zero-trust contract & geometry validation.
  umx_err Attach(RegionView region, const ZeroCopyRingConfig &expected_cfg) noexcept;

  bool valid() const noexcept {
    return contract_ != nullptr && hot_ != nullptr && arena_ != nullptr;
  }
  explicit operator bool() const noexcept { return valid(); }

  const ChannelContractHeader *contract() const noexcept { return contract_; }
  ChannelHotHeader *hot() const noexcept { return hot_; }
  ZeroCopyArenaHeader *arena() const noexcept { return arena_; }
  uint8_t *base() const noexcept { return base_; }

  size_t ArenaCapacity() const noexcept {
    return arena_ ? static_cast<size_t>(arena_->arena_bytes) : 0u;
  }
  uint32_t GranuleBytes() const noexcept {
    return arena_ ? arena_->granule_bytes : 0u;
  }
  size_t FreeArenaBytes() const noexcept;

  uint32_t SubscriberCount() const noexcept {
    return hot_ ? hot_->active_subs.load(std::memory_order_acquire) : 0u;
  }
  uint32_t PublisherCount() const noexcept {
    return hot_ ? hot_->active_pubs.load(std::memory_order_acquire) : 0u;
  }
  uint32_t Epoch() const noexcept {
    return hot_ ? hot_->epoch.load(std::memory_order_acquire) : 0u;
  }

  /// Scan HeldTable for dead OS processes (`ESRCH`) and reclaim leaked SampleViews
  /// and RejectNew subscriber cursors. Returns number of reclaimed endpoints.
  uint32_t ReclaimStaleEndpoints() noexcept;

  /// Explicitly reclaim all resources held by `dead_owner_id` (non-zero PID/owner tag).
  uint32_t ReclaimOwner(uint32_t dead_owner_id) noexcept;

 private:
  friend class ZeroCopyWriter;
  friend class ZeroCopyReader;
  friend class ZeroCopyLoan;
  friend class SampleView;

  uint8_t *DescPtr(uint32_t phys_idx) const noexcept {
    return base_ + contract_->ring_offset +
           static_cast<size_t>(phys_idx) * contract_->slot_stride;
  }
  uint8_t *HeldPtr(uint32_t ep_idx) const noexcept;
  uint8_t *ArenaBase() const noexcept {
    return base_ + static_cast<size_t>(contract_->pool_offset);
  }
  ConsumerEntry *ConsumerTable() const noexcept {
    return reinterpret_cast<ConsumerEntry *>(base_ +
                                             contract_->consumer_table_offset);
  }

  void AdvanceConsumedSeq() noexcept;
  bool TryAdvanceRelease() noexcept;

  uint8_t *base_{nullptr};
  size_t size_{0};
  const ChannelContractHeader *contract_{nullptr};
  ChannelHotHeader *hot_{nullptr};
  ZeroCopyArenaHeader *arena_{nullptr};
};

/// Move-only RAII writer handle for zero-copy in-place variable-length construction.
/// Automatically discards the loan and reclaims arena bytes on scope exit if not sent.
class ZeroCopyLoan {
 public:
  ZeroCopyLoan() noexcept = default;
  ~ZeroCopyLoan() noexcept { Discard(); }

  ZeroCopyLoan(const ZeroCopyLoan &) = delete;
  ZeroCopyLoan &operator=(const ZeroCopyLoan &) = delete;

  ZeroCopyLoan(ZeroCopyLoan &&other) noexcept;
  ZeroCopyLoan &operator=(ZeroCopyLoan &&other) noexcept;

  bool valid() const noexcept { return payload_ != nullptr; }
  explicit operator bool() const noexcept { return valid(); }

  void *data() noexcept { return payload_; }
  const void *data() const noexcept { return payload_; }
  uint8_t *bytes() noexcept { return static_cast<uint8_t *>(payload_); }
  uint32_t capacity() const noexcept { return capacity_; }
  uint32_t seq() const noexcept { return seq_; }

  /// Commit `actual_len` (<= capacity()) bytes and shrink unused trailing granules
  /// back into the arena when no concurrent writer has allocated behind this loan.
  umx_err Send(uint32_t actual_len, uint64_t stamp_ns = 0,
               uint16_t flags = 0) noexcept;

  void Discard() noexcept;

 private:
  friend class ZeroCopyWriter;

  ZeroCopyRing ring_{};
  uint8_t *desc_ptr_{nullptr};
  void *payload_{nullptr};
  uint32_t capacity_{0};
  uint32_t seq_{0};
  uint32_t next_seq13_{0};
  uint32_t source_id_{0};
};

/// Move-only RAII zero-copy read lease pointing directly into the shared Byte Arena.
/// Decrements descriptor refcount and triggers FIFO arena reclamation on destruction.
class SampleView {
 public:
  SampleView() noexcept = default;
  ~SampleView() noexcept { Release(); }

  SampleView(const SampleView &) = delete;
  SampleView &operator=(const SampleView &) = delete;

  SampleView(SampleView &&other) noexcept;
  SampleView &operator=(SampleView &&other) noexcept;

  bool valid() const noexcept { return data_ != nullptr; }
  explicit operator bool() const noexcept { return valid(); }

  const void *data() const noexcept { return data_; }
  const uint8_t *bytes() const noexcept {
    return static_cast<const uint8_t *>(data_);
  }
  uint32_t size() const noexcept { return meta_.payload_len; }
  const SampleMeta &meta() const noexcept { return meta_; }

  void Release() noexcept;

 private:
  friend class ZeroCopyReader;

  ZeroCopyRing ring_{};
  uint8_t *desc_ptr_{nullptr};
  const void *data_{nullptr};
  SampleMeta meta_{};
  uint32_t held_token_{0};
  int8_t ep_slot_{-1};
  int8_t held_idx_{-1};
};

/// Publisher endpoint attached to a ZeroCopyRing.
class ZeroCopyWriter {
 public:
  ZeroCopyWriter() noexcept = default;
  ~ZeroCopyWriter() noexcept { Close(); }

  ZeroCopyWriter(const ZeroCopyWriter &) = delete;
  ZeroCopyWriter &operator=(const ZeroCopyWriter &) = delete;

  ZeroCopyWriter(ZeroCopyWriter &&other) noexcept;
  ZeroCopyWriter &operator=(ZeroCopyWriter &&other) noexcept;

  umx_err Bind(const ZeroCopyRing &ring, uint32_t source_id = 0) noexcept;
  void Close() noexcept;

  bool valid() const noexcept { return ring_.valid(); }
  explicit operator bool() const noexcept { return valid(); }

  /// Reserve `size` contiguous bytes in the arena for zero-copy in-place writing.
  umx_err LoanBytes(uint32_t size, ZeroCopyLoan *out_loan) noexcept;

  /// Convenience helper: LoanBytes(size) + memcpy + Send(size).
  umx_err Publish(const void *data, uint32_t size, uint64_t stamp_ns = 0,
                  uint16_t flags = 0) noexcept;

  uint32_t SubscriberCount() const noexcept { return ring_.SubscriberCount(); }

 private:
  bool EvictOneOldestForSpace() noexcept;

  ZeroCopyRing ring_{};
  uint32_t source_id_{0};
  uint32_t writer_pid_{0};
  uint32_t cached_tail_gran_{0};
  uint32_t cached_min_seq_{0};
  uint32_t cached_strict_mask_{0};
  bool registered_{false};
};

/// Subscriber endpoint attached to a ZeroCopyRing (1-writer N-reader zero-copy).
class ZeroCopyReader {
 public:
  ZeroCopyReader() noexcept = default;
  ~ZeroCopyReader() noexcept { Close(); }

  ZeroCopyReader(const ZeroCopyReader &) = delete;
  ZeroCopyReader &operator=(const ZeroCopyReader &) = delete;

  ZeroCopyReader(ZeroCopyReader &&other) noexcept;
  ZeroCopyReader &operator=(ZeroCopyReader &&other) noexcept;

  /// Bind to `ring`. When `owner_id == 0` on POSIX SHM builds, defaults to OS PID
  /// for automatic SIGKILL HeldTable crash reclamation.
  umx_err Bind(const ZeroCopyRing &ring,
               ConsumePolicy policy = ConsumePolicy::kSequential,
               uint32_t owner_id = 0) noexcept {
    SubscribeOptions opts{};
    opts.consume = policy;
    opts.owner_id = owner_id;
    return Bind(ring, opts);
  }
  umx_err Bind(const ZeroCopyRing &ring, const SubscribeOptions &opts) noexcept;
  void Close() noexcept;

  bool valid() const noexcept { return ring_.valid(); }
  explicit operator bool() const noexcept { return valid(); }

  bool HasData() const noexcept;

  /// Block until unread data arrives, `timeout_ns` expires, or interrupted by
  /// signal (`EINTR`) / `*cancel == true` (`timeout_ns < 0` waits indefinitely).
  umx_err WaitForData(int64_t timeout_ns,
                      const std::atomic<bool> *cancel = nullptr) const noexcept;

  /// Build a WaitChannelItem for multi-channel single-thread WaitAnyChannel().
  WaitChannelItem MakeWaitItem() const noexcept;

  /// Acquire a zero-copy read-only SampleView without copying payload bytes.
  umx_err TryTakeView(SampleView *out_view) noexcept;

  uint64_t dropped_count() const noexcept { return dropped_count_; }
  uint32_t next_seq() const noexcept { return next_seq_; }
  uint32_t group_id() const noexcept { return group_id_; }
  bool is_strict() const noexcept { return is_strict_; }

 private:
  uint32_t ComputeInitialCursor() const noexcept;
  void SyncCursorForCurrentEpoch() noexcept;
  void PublishReaderCursor() noexcept;
  umx_err TryTakeViewGrouped(SampleView *out_view) noexcept;

  ZeroCopyRing ring_{};
  ConsumePolicy policy_{ConsumePolicy::kSequential};
  DeliveryMode delivery_{DeliveryMode::kAuto};
  StartPosition start_pos_{StartPosition::kAuto};
  uint32_t group_id_{0};
  bool is_strict_{false};
  uint32_t epoch_{0};
  uint32_t next_seq_{0};
  uint64_t dropped_count_{0};
  uint32_t owner_id_{0};
  int8_t ep_slot_{-1};
  int8_t consumer_slot_{-1};
  bool registered_{false};
  bool has_stall_timer_{false};
  uint32_t stalled_seq_{0};
  uint64_t stall_since_ns_{0};
};

}  // namespace umx
