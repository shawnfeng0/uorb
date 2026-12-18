#pragma once

#include <uevent/uevent_source.h>
#include <uorb/uorb.h>

#include <atomic>
#include <cstddef>
#include <cstdint>

#include "base/intrusive_list/forward_list.h"

#ifndef UORB_ENABLE_PUBLISH_TIMESTAMP
#define UORB_ENABLE_PUBLISH_TIMESTAMP 0
#endif

namespace uORBTest {
class UnitTest;
}

namespace uorb {
namespace detail {

// Intrusive waiter entry inheriting uevent::EventSource so an attached waiter embeds
// both its EventSource and DeviceNode waiter node with zero extra pointers.
struct WaiterEntry : public uevent::EventSource {
  std::atomic<uint8_t> signaled{0};
  uint8_t attached{0};
  std::atomic<uint8_t> waiter_registered{0};
  WaiterEntry *prev{nullptr};
  WaiterEntry *next{nullptr};
  ~WaiterEntry() override = default;
};
static_assert(alignof(WaiterEntry) >= 2u,
              "WaiterEntry must be at least 2-byte aligned for ARMED bit tagging");

}  // namespace detail

class DeviceMaster;

/**
 * Per-object device instance.
 */
class DeviceNode {
  friend DeviceMaster;

 public:
  DeviceNode(const DeviceNode &) = delete;
  DeviceNode(DeviceNode &&) = delete;
  DeviceNode &operator=(const DeviceNode &) = delete;
  DeviceNode &operator=(DeviceNode &&) = delete;

  // Publish data to this node (lock-free Try-CAS; returns ORB_ERR_BUSY on concurrent write collision).
  orb_err Publish(const void *data);

  // Variable-length byte-stream publish / loan / copy APIs (only valid when is_bytes() is true).
  orb_err PublishBytes(const void *data, size_t len);
  orb_err LoanBytes(size_t max_len, orb_bytes_loan_t *loan);
  orb_err LoanBytesSend(orb_bytes_loan_t *loan, size_t actual_len);
  void LoanBytesCancel(orb_bytes_loan_t *loan);
  orb_err CopyBytes(void *dst, size_t dst_cap, size_t *out_len, unsigned *sub_pos) const;

  void FillStatus(orb_status *status) const;

  void add_subscriber();
  void remove_subscriber();
  uint8_t subscriber_count() const {
    const uint32_t c =
        (packed_meta_.load(std::memory_order_acquire) >> kSubCountShift) & kCountFieldMask;
    return static_cast<uint8_t>(c > kMaxCounterValue ? kMaxCounterValue : c);
  }
  void mark_untracked_subscriber();

  void add_publisher();
  void remove_publisher();
  uint8_t publisher_count() const {
    const uint32_t c =
        (packed_meta_.load(std::memory_order_acquire) >> kPubCountShift) & kCountFieldMask;
    return static_cast<uint8_t>(c > kMaxCounterValue ? kMaxCounterValue : c);
  }
  void mark_untracked_publisher();

  // Register / unregister / lock-free rearm an EventSource waiter woken on Publish().
  bool RegisterWaiter(detail::WaiterEntry *entry);
  bool UnregisterWaiter(detail::WaiterEntry *entry);
  void RearmWaiter(detail::WaiterEntry *entry);

  // Returns the number of updated samples (fixed) or pending bytes (bytes topic) relative to 'generation'
  unsigned updates_available(unsigned generation) const;
  unsigned initial_generation() const;

  const orb_metadata &meta() const { return meta_; }
  bool is_bytes() const { return meta_.o_size == 0u; }
  uint8_t instance() const {
    return static_cast<uint8_t>(packed_meta_.load(std::memory_order_relaxed) >> kInstanceShift);
  }

  /**
   * Copies data and the corresponding generation
   * from a node to the buffer provided.
   *
   * @param dst
   *   The buffer into which the data is copied.
   * @param sub_generation
   *   The generation that was copied.
   * @return bool
   *   Returns true if the data was copied.
   */
  bool Copy(void *dst, unsigned *sub_generation) const;

 private:
  friend uORBTest::UnitTest;

  // Inline control header placed immediately after DeviceNode ONLY for variable-length byte-stream topics.
  // Keeps fixed-size DeviceNode at 0 B extra overhead (20 B on 32-bit / 32 B on 64-bit).
  struct BytesRingHeader {
    std::atomic<uint32_t> write_pos{0};
    std::atomic<uint32_t> evict_probe_pos{0};
    std::atomic<uint32_t> evict_pos{0};
    std::atomic<uint32_t> last_frame_pos{0};
    std::atomic<uint32_t> read_epoch{0};
    mutable std::atomic<uint32_t> epoch_readers[2];
    uint32_t cap_bytes{0};
    uint32_t pos_mod{0};
    uint32_t unacked_evict{0};
  };

  static constexpr uint8_t kMaxCounterValue = 0x7Fu;
  static constexpr uintptr_t kWaitArmedBit = 1u;

  // STATE_PP (queue_size == 1) ctrl_ layout: [30b gen (1..0x3FFFFFFF, 0=unpub) | 1b WRITING | 1b active_idx]
  static constexpr uint32_t kStateActiveMask = 0x00000001u;
  static constexpr uint32_t kStateWritingBit = 0x00000002u;
  static constexpr uint32_t kStateGenShift = 2u;
  static constexpr uint32_t kStateGenMask = 0x3FFFFFFFu;

  // Queue (queue_size >= 2) & Bytes ctrl_ layout: [31b commit_gen/publish_count | 1b WRITING]
  static constexpr uint32_t kQueueWritingBit = 0x00000001u;
  static constexpr uint32_t kQueueGenShift = 1u;
  static constexpr uint32_t kQueueGenMask = 0x7FFFFFFFu;

  // Variable-length byte ring frame header layout: [2b tag | 30b len/skip]
  static constexpr uint32_t kBytesHdrShift = 30u;
  static constexpr uint32_t kBytesHdrTagMask = 0x3u << kBytesHdrShift;
  static constexpr uint32_t kBytesHdrValMask = (1u << kBytesHdrShift) - 1u;
  static constexpr uint32_t kBytesHdrFree = 0u;
  static constexpr uint32_t kBytesHdrData = 1u << kBytesHdrShift;
  static constexpr uint32_t kBytesHdrSkip = 2u << kBytesHdrShift;
  static constexpr uint32_t kBytesMinCap = 8u;
  static constexpr uint32_t kBytesMaxCap = 0x10000000u;  // 256 MiB (guarantees pos_mod >= 15 * cap)

  // Packed atomic packed_meta_ layout:
  //   bits [3:0]   : state_flags (kFlagPublished, kFlagUntrackedSub, kFlagUntrackedPub)
  //   bits [13:4]  : publisher_count (10 bits, 0..1023; clamped to kMaxCounterValue on read)
  //   bits [23:14] : subscriber_count (10 bits, 0..1023; clamped to kMaxCounterValue on read)
  //   bits [31:24] : instance (8 bits, immutable after construction)
  static constexpr uint32_t kFlagPublished = 1u << 0;
  static constexpr uint32_t kFlagUntrackedSub = 1u << 1;
  static constexpr uint32_t kFlagUntrackedPub = 1u << 2;
  static constexpr uint32_t kPubCountShift = 4u;
  static constexpr uint32_t kSubCountShift = 14u;
  static constexpr uint32_t kInstanceShift = 24u;
  static constexpr uint32_t kCountFieldMask = 0x3FFu;
  static constexpr uint32_t kPubCountUnit = 1u << kPubCountShift;
  static constexpr uint32_t kSubCountUnit = 1u << kSubCountShift;

#if UORB_ENABLE_PUBLISH_TIMESTAMP && (UINTPTR_MAX <= 0xFFFFFFFFu)
  // High-bit SeqLock marker in last_pub_time_hi_ (eliminates dedicated seq word on 32-bit MCU).
  static constexpr uint32_t kTsUpdatingBit = 0x80000000u;
#endif

  static bool IsPowerOfTwo(uint32_t v) { return (v != 0u) && ((v & (v - 1u)) == 0u); }

  static uint32_t ComputeGenMod(uint32_t q) {
    return (q <= 1u || IsPowerOfTwo(q)) ? 0u : ((kQueueGenMask / q) * q);
  }

  static size_t SlotStride(uint16_t item_sz) {
    constexpr size_t kAlign = sizeof(uint32_t);
    return (item_sz == 0u)
               ? kAlign
               : ((static_cast<size_t>(item_sz) + kAlign - 1u) & ~(kAlign - 1u));
  }

  static uint32_t AlignedBytesCapacity(const struct orb_metadata &meta) {
    const uint32_t raw_cap = orb_meta_bytes_capacity(&meta);
    if (raw_cap < kBytesMinCap || raw_cap > kBytesMaxCap) {
      return 0u;
    }
    const uint32_t aligned = (raw_cap + 3u) & ~3u;
    return (aligned <= kBytesMaxCap) ? aligned : 0u;
  }

  static size_t AllocationSize(const struct orb_metadata &meta) {
    if (orb_meta_is_bytes(&meta)) {
      const uint32_t cap = AlignedBytesCapacity(meta);
      if (cap == 0u) {
        return 0u;
      }
      const size_t overhead = sizeof(DeviceNode) + sizeof(BytesRingHeader);
      if (static_cast<size_t>(cap) > SIZE_MAX - overhead) {
        return 0u;
      }
      return overhead + static_cast<size_t>(cap);
    }
    if (meta.o_queue_size > 0xFFFFu) {
      return 0u;
    }
    const uint16_t q =
        (meta.o_queue_size == 0u) ? 1u : static_cast<uint16_t>(meta.o_queue_size);
    const size_t slots = (q == 1u) ? 2u : static_cast<size_t>(q);
    const size_t stride = SlotStride(meta.o_size);
    if (stride > (SIZE_MAX - sizeof(DeviceNode)) / slots) {
      return 0u;
    }
    return sizeof(DeviceNode) + slots * stride;
  }

  uint16_t item_size() const { return meta_.o_size; }

  uint16_t queue_size() const {
    return (meta_.o_queue_size == 0u) ? 1u : static_cast<uint16_t>(meta_.o_queue_size);
  }

  bool is_state_pp() const { return !is_bytes() && queue_size() == 1u; }

  uint32_t physical_slots() const {
    const uint16_t q = queue_size();
    return (q == 1u) ? 2u : static_cast<uint32_t>(q);
  }

  uint32_t gen_mod() const { return ComputeGenMod(queue_size()); }

  uint8_t *ring_buffer() {
    return reinterpret_cast<uint8_t *>(this) + sizeof(DeviceNode);
  }

  const uint8_t *ring_buffer() const {
    return reinterpret_cast<const uint8_t *>(this) + sizeof(DeviceNode);
  }

  BytesRingHeader *bytes_header() {
    return reinterpret_cast<BytesRingHeader *>(ring_buffer());
  }

  const BytesRingHeader *bytes_header() const {
    return reinterpret_cast<const BytesRingHeader *>(ring_buffer());
  }

  uint8_t *bytes_ring() {
    return ring_buffer() + sizeof(BytesRingHeader);
  }

  const uint8_t *bytes_ring() const {
    return ring_buffer() + sizeof(BytesRingHeader);
  }

  void BytesReserveLocked(BytesRingHeader *hdr, uint32_t fb, bool for_loan,
                          uint32_t *out_frame_pos, uint32_t *out_skip_pos,
                          uint32_t *out_skip_len);
  void BytesCommitLocked(BytesRingHeader *hdr, uint32_t frame_pos, uint32_t skip_pos,
                         uint32_t skip_len, uint32_t actual_len, uint32_t cur_ctrl);

  static size_t GenSlot(uint32_t g, uint32_t q, uint32_t mod) {
    return (mod == 0u) ? static_cast<size_t>(g & (q - 1u))
                       : static_cast<size_t>(g % q);
  }

  static uint32_t GenInc(uint32_t g, uint32_t mod) {
    if (mod == 0u) {
      return (g + 1u) & kQueueGenMask;
    }
    const uint32_t n = g + 1u;
    return (n == mod) ? 0u : n;
  }

  static uint32_t GenSub(uint32_t g, uint32_t d, uint32_t mod) {
    if (mod == 0u) {
      return (g - d) & kQueueGenMask;
    }
    return (g >= d) ? (g - d) : (mod - (d - g));
  }

  static uint32_t GenDist(uint32_t cur, uint32_t sub, uint32_t mod) {
    if (mod == 0u) {
      return (cur - sub) & kQueueGenMask;
    }
    return (cur >= sub) ? (cur - sub) : ((mod - sub) + cur);
  }

  void StoreLastPublishTime(uint64_t ts);
  uint64_t LoadLastPublishTime() const;
  void NotifyWaiters();

  // Lock ordering:
  //   g_wait_stripes[] (PI) -> g_notify_stripes[] (PI) -> EventPoll::mu_ (strict DAG; no user code)
  //   Publish() / Copy() / RearmWaiter() -> 100% lock-free (0 B per-slot metadata; 0 runtime allocations)
  // Trailing ring buffer is allocated contiguously immediately after DeviceNode (offset == sizeof(DeviceNode)):
  //   - queue_size == 1 (STATE_PP): 2 * SlotStride(o_size) ping-pong slots; ctrl_=[30b gen | WRITING | active_idx]
  //   - queue_size >= 2 (Queue): queue_size * SlotStride(o_size) ring slots; ctrl_=[31b commit_gen | WRITING]
  // Size: 32 B (x86_64) / 20 B (32-bit) with UORB_ENABLE_PUBLISH_TIMESTAMP=0 (default),
  //       or 40 B / 28 B with -DUORB_ENABLE_PUBLISH_TIMESTAMP=1.
  const orb_metadata &meta_; /**< object metadata information */
#if UORB_ENABLE_PUBLISH_TIMESTAMP && (UINTPTR_MAX > 0xFFFFFFFFu)
  std::atomic<uint64_t> last_publish_time_us_{0}; /**< monotonic timestamp of last Publish() */
#endif
  std::atomic<uintptr_t> waiters_head_{0}; /**< intrusive waiter stack + bit-0 ARMED edge flag */
  intrusive_list::forward_list_node device_list_node_{};

#if UORB_ENABLE_PUBLISH_TIMESTAMP && (UINTPTR_MAX <= 0xFFFFFFFFu)
  std::atomic<uint32_t> last_pub_time_lo_{0};
  std::atomic<uint32_t> last_pub_time_hi_{0}; /**< bits [30:0]=high ts, bit 31=kTsUpdatingBit */
#endif
  std::atomic<uint32_t> ctrl_{0};        /**< unified lock-free control word (STATE_PP or Queue) */
  std::atomic<uint32_t> packed_meta_;    /**< [instance(8b) | sub(10b) | pub(10b) | flags(4b)] */

  DeviceNode(const struct orb_metadata &meta, uint8_t instance);
  ~DeviceNode() = default;
};
}  // namespace uorb
