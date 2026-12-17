#pragma once

#include <uevent/uevent_source.h>
#include <uorb/uorb.h>

#include <atomic>
#include <cstddef>
#include <cstdint>

#include "base/intrusive_list/forward_list.h"

namespace uORBTest {
class UnitTest;
}

namespace uorb {
namespace detail {

// Intrusive waiter entry linking a uORB subscriber's uevent::EventSource into
// DeviceNode's striped publish notification list (zero heap allocation, O(1) add/remove).
struct WaiterEntry {
  uevent::EventSource *source{nullptr};
  WaiterEntry *prev{nullptr};
  WaiterEntry *next{nullptr};
  std::atomic<uint8_t> signaled{0};
  uint8_t attached{0};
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

  // Borrow / publish / discard a topic-owned message buffer for stack-free writes.
  orb_err Loan(void **out_msg);
  orb_err PublishLoaned(void *loaned_msg);
  void DiscardLoan(void *loaned_msg);

  void FillStatus(orb_status *status) const;

  void add_subscriber();
  void remove_subscriber();
  uint8_t subscriber_count() const {
    const uint32_t c = subscriber_count_.load(std::memory_order_acquire);
    return static_cast<uint8_t>(c > kMaxCounterValue ? kMaxCounterValue : c);
  }
  void mark_untracked_subscriber();

  void add_publisher();
  void remove_publisher();
  uint8_t publisher_count() const {
    const uint32_t c = publisher_count_.load(std::memory_order_acquire);
    return static_cast<uint8_t>(c > kMaxCounterValue ? kMaxCounterValue : c);
  }
  void mark_untracked_publisher();

  // Register / unregister / lock-free rearm an EventSource waiter woken on Publish().
  bool RegisterWaiter(detail::WaiterEntry *entry);
  bool UnregisterWaiter(detail::WaiterEntry *entry);
  void RearmWaiter(detail::WaiterEntry *entry);

  // Returns the number of updated data relative to the parameter 'generation'
  unsigned updates_available(unsigned generation) const;
  unsigned initial_generation() const;

  const orb_metadata &meta() const { return meta_; }
  uint8_t instance() const { return instance_; }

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

  static constexpr uint8_t kMaxCounterValue = 0x7Fu;
  static constexpr uintptr_t kWaitArmedBit = 1u;

  // STATE_PP (queue_size_ == 1) ctrl_ layout: [30b gen (1..0x3FFFFFFF, 0=unpub) | 1b WRITING | 1b active_idx]
  static constexpr uint32_t kStateActiveMask = 0x00000001u;
  static constexpr uint32_t kStateWritingBit = 0x00000002u;
  static constexpr uint32_t kStateGenShift = 2u;
  static constexpr uint32_t kStateGenMask = 0x3FFFFFFFu;

  // Queue (queue_size_ >= 2) ctrl_ layout: [31b commit_gen | 1b WRITING]
  static constexpr uint32_t kQueueWritingBit = 0x00000001u;
  static constexpr uint32_t kQueueGenShift = 1u;
  static constexpr uint32_t kQueueGenMask = 0x7FFFFFFFu;

  // Packed atomic state_flags_ bits
  static constexpr uint8_t kFlagPublished = 1u << 0;
  static constexpr uint8_t kFlagUntrackedSub = 1u << 1;
  static constexpr uint8_t kFlagUntrackedPub = 1u << 2;

  static size_t AllocationSize(const struct orb_metadata &meta) {
    const uint16_t q = (meta.o_queue_size == 0u) ? 1u : meta.o_queue_size;
    const size_t slots = (q == 1u) ? 2u : static_cast<size_t>(q);
    constexpr size_t kAlign = sizeof(uint32_t);
    const size_t stride =
        (meta.o_size == 0u)
            ? kAlign
            : ((static_cast<size_t>(meta.o_size) + kAlign - 1u) & ~(kAlign - 1u));
    if (stride > (SIZE_MAX - sizeof(DeviceNode)) / slots) {
      return 0u;
    }
    return sizeof(DeviceNode) + slots * stride;
  }

  bool is_state_pp() const { return queue_size_ == 1u; }

  uint32_t physical_slots() const {
    return is_state_pp() ? 2u : static_cast<uint32_t>(queue_size_);
  }

  size_t slot_stride() const {
    constexpr size_t kAlign = sizeof(uint32_t);
    return (item_size_ == 0u)
               ? kAlign
               : ((static_cast<size_t>(item_size_) + kAlign - 1u) & ~(kAlign - 1u));
  }

  uint8_t *ring_buffer() {
    return reinterpret_cast<uint8_t *>(this) + sizeof(DeviceNode);
  }

  const uint8_t *ring_buffer() const {
    return reinterpret_cast<const uint8_t *>(this) + sizeof(DeviceNode);
  }

  size_t GenSlot(uint32_t g) const {
    return (gen_mod_ == 0u) ? static_cast<size_t>(g & (static_cast<uint32_t>(queue_size_) - 1u))
                            : static_cast<size_t>(g % static_cast<uint32_t>(queue_size_));
  }

  uint32_t GenInc(uint32_t g) const {
    if (gen_mod_ == 0u) {
      return (g + 1u) & kQueueGenMask;
    }
    const uint32_t n = g + 1u;
    return (n == gen_mod_) ? 0u : n;
  }

  uint32_t GenSub(uint32_t g, uint32_t d) const {
    if (gen_mod_ == 0u) {
      return (g - d) & kQueueGenMask;
    }
    return (g >= d) ? (g - d) : (gen_mod_ - (d - g));
  }

  uint32_t GenDist(uint32_t cur, uint32_t sub) const {
    if (gen_mod_ == 0u) {
      return (cur - sub) & kQueueGenMask;
    }
    return (cur >= sub) ? (cur - sub) : ((gen_mod_ - sub) + cur);
  }

  void StoreLastPublishTime(uint64_t ts);
  uint64_t LoadLastPublishTime() const;
  void NotifyWaiters();

  // Lock ordering:
  //   g_wait_stripes[] (PI) -> EventSource::notify_mu_ (PI) -> EventPoll::mu_ (strict DAG; no user code)
  //   Publish() / Copy() / Loan() / RearmWaiter() -> 100% lock-free (0 B per-slot metadata)
  // Trailing ring buffer is allocated contiguously immediately after DeviceNode (offset == sizeof(DeviceNode)):
  //   - queue_size_ == 1 (STATE_PP): 2 * slot_stride() ping-pong payload slots; ctrl_=[30b gen | WRITING | active_idx]
  //   - queue_size_ >= 2 (Queue): queue_size_ * slot_stride() ring slots; ctrl_=[31b commit_gen | WRITING]
  // Fields ordered tightly (8B -> 4B -> 2B -> 1B) -> 64 B (x86_64) / 52 B (32-bit).
  const orb_metadata &meta_;                    /**< object metadata information */
  std::atomic<uint8_t *> loan_buffer_{nullptr}; /**< lazy single-slot loan staging buffer (guarded by loan_in_use_ CAS) */
#if UINTPTR_MAX > 0xFFFFFFFFu
  std::atomic<uint64_t> last_publish_time_us_{0}; /**< monotonic timestamp of last Publish() */
#endif
  std::atomic<uintptr_t> waiters_head_{0}; /**< intrusive waiter stack + bit-0 ARMED edge flag */
  intrusive_list::forward_list_node device_list_node_{};

#if UINTPTR_MAX <= 0xFFFFFFFFu
  std::atomic<uint32_t> last_pub_time_seq_{0};
  std::atomic<uint32_t> last_pub_time_lo_{0};
  std::atomic<uint32_t> last_pub_time_hi_{0};
#endif
  std::atomic<uint32_t> ctrl_{0};       /**< unified lock-free control word (STATE_PP or Queue) */
  const uint32_t gen_mod_;              /**< 0 for STATE_PP or pow2 queues; else exact multiple <= 0x7FFFFFFF */
  std::atomic<uint32_t> subscriber_count_{0};
  std::atomic<uint32_t> publisher_count_{0};

  const uint16_t item_size_;             /**< cached object size */
  const uint16_t queue_size_;            /**< exact logical maximum elements in the queue */
  const uint8_t instance_;               /**< orb multi instance identifier */
  std::atomic<bool> loan_in_use_{false}; /**< true while a loan is checked out */
  std::atomic<uint8_t> state_flags_{0};  /**< packed kFlag* atomic bits */

  DeviceNode(const struct orb_metadata &meta, uint8_t instance);
  ~DeviceNode();
};
}  // namespace uorb
