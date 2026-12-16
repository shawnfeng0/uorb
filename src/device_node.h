#pragma once

#include <uevent/uevent_source.h>
#include <uorb/uorb.h>

#include <atomic>
#include <cstdint>

#include "base/intrusive_list/forward_list.h"
#include "base/mutex.h"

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

  // Publish data to this node.
  bool Publish(const void *data);

  // Pre-allocate ring buffer storage so subsequent Publish() calls perform zero allocations.
  bool EnsureBuffer();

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
  static constexpr uint32_t kStateGenMask = 0x7FFFFFFFu;
  static constexpr uintptr_t kWaitArmedBit = 1u;

  bool is_state_pp() const { return queue_size_ == 1u; }

  size_t GenSlot(uint32_t g) const {
    return (gen_mod_ == 0u) ? static_cast<size_t>(g & physical_mask_)
                            : static_cast<size_t>(g % physical_slots_);
  }

  uint32_t GenInc(uint32_t g) const {
    if (gen_mod_ == 0u) {
      return g + 1u;
    }
    const uint32_t n = g + 1u;
    return (n == gen_mod_) ? 0u : n;
  }

  uint32_t GenSub(uint32_t g, uint32_t d) const {
    if (gen_mod_ == 0u) {
      return g - d;
    }
    return (g >= d) ? (g - d) : (gen_mod_ - (d - g));
  }

  uint32_t GenDist(uint32_t cur, uint32_t sub) const {
    if (gen_mod_ == 0u) {
      return cur - sub;
    }
    return (cur >= sub) ? (cur - sub) : ((gen_mod_ - sub) + cur);
  }

  void StoreLastPublishTime(uint64_t ts);
  uint64_t LoadLastPublishTime() const;
  void NotifyWaiters();

  // --- Group 1: Writer-only mutex (isolated from lock-free Copy() readers) ---
  // Lock ordering:
  //   data_lock_ (PI)      → leaf lock (only serializes concurrent writers & lazy allocation)
  //   g_wait_stripes[] (PI) → EventSource::notify_mu_ (PI) → EventPoll::mu_ (strict DAG; no user code)
  //   RearmWaiter() & Copy() → 100% lock-free (never acquire data_lock_ or g_wait_stripes[])
  // data_lock_ only serializes concurrent writers in Publish(). Keeping it at
  // the front prevents writer lock-contention cache traffic from invalidating
  // the reader-hot fields in Group 3 (buffer_, slot geometry, state_ctrl_ / generation_).
  mutable base::Mutex data_lock_{};  // protects: buffer_ allocation & writes, state_ctrl_/generation_ writes
#if UINTPTR_MAX > 0xFFFFFFFFu
  std::atomic<uint64_t> last_publish_time_us_{0}; /**< monotonic timestamp of last Publish() */
#else
  std::atomic<uint32_t> last_pub_time_seq_{0};
  std::atomic<uint32_t> last_pub_time_lo_{0};
  std::atomic<uint32_t> last_pub_time_hi_{0};
#endif
  std::atomic<uint8_t *> loan_buffer_{nullptr};   /**< lazy single-slot loan staging buffer */
  std::atomic<bool> loan_in_use_{false};          /**< true while a loan is checked out */

  // --- Group 2: Cold / low-frequency waiter & lifecycle fields ---
  // Waiter list synchronization uses global striped PI mutexes keyed by DeviceNode*,
  // plus bit-0 ARMED edge tagging in waiters_head_ to keep uncontended Publish() lock-free.
  std::atomic<uintptr_t> waiters_head_{0};
  intrusive_list::forward_list_node device_list_node_{};
  std::atomic<uint32_t> subscriber_count_{0};
  std::atomic<uint32_t> publisher_count_{0};
  std::atomic<bool> has_untracked_subscriber_{false};
  std::atomic<bool> has_untracked_publisher_{false};

  // --- Group 3: Reader-hot block (all fields touched by lock-free Copy()) ---
  // Fits tightly on cache lines, isolated from data_lock_.
  const orb_metadata &meta_; /**< object metadata information */

  // Lock-free reader / PI-mutex-serialized writer slot storage (single allocation):
  //   - queue_size_ == 1 (STATE_PP): 2 * slot_stride_ ping-pong payload slots; state_ctrl_ encodes [31b gen | 1b active_idx].
  //   - queue_size_ >= 2 (Queue): physical_slots_ * slot_stride_ + physical_slots_ * atomic<uint32_t> seq tags (exact depth, no pow2 rounding).
  std::atomic<uint8_t *> buffer_{nullptr};

  const uint32_t physical_slots_; /**< (queue_size_ == 1) ? 2 : queue_size_ */
  const uint32_t physical_mask_;  /**< physical_slots_ - 1 when pow2, else 0 */
  const uint32_t gen_mod_;        /**< 0 for STATE_PP or pow2 queues; else exact multiple <= 0x7FFFFFFF */
  const size_t payload_words_;    /**< max(1, ceil(item_size_ / sizeof(size_t))) */
  const size_t slot_stride_;      /**< payload_words_ * sizeof(size_t) */
  const size_t seq_offset_;       /**< byte offset of per-slot uint32_t seq array in buffer_ (unused in STATE_PP) */
  std::atomic<uint32_t> state_ctrl_{0};  /**< STATE_PP control word: [gen(31b) | active_idx(1b)], 0 = unpublished */
  std::atomic_uint32_t generation_{0};   /**< object generation count (queue_size_ >= 2) */
  const uint16_t item_size_;             /**< cached object size */
  const uint16_t queue_size_;            /**< exact logical maximum elements in the queue */
  const uint8_t instance_;               /**< orb multi instance identifier */
  std::atomic<bool> has_published_{false}; /**< true once at least one publish completed (queue_size_ >= 2) */

  DeviceNode(const struct orb_metadata &meta, uint8_t instance);
  ~DeviceNode();
};
}  // namespace uorb
