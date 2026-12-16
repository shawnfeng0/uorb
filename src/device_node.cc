#include "device_node.h"

#include <pthread.h>

#include <cstring>
#include <new>
#include <type_traits>

#include "base/allocator.h"

static_assert(alignof(std::atomic<size_t>) >= alignof(std::atomic<uint32_t>),
              "payload alignment must satisfy trailing uint32_t seq array alignment");
static_assert(sizeof(std::atomic<size_t>) % alignof(std::atomic<uint32_t>) == 0,
              "payload byte stride must keep trailing uint32_t seq array aligned");
static_assert(std::is_trivially_destructible<std::atomic<size_t>>::value,
              "atomic<size_t> must be trivially destructible");
static_assert(std::is_trivially_destructible<std::atomic<uint32_t>>::value,
              "atomic<uint32_t> must be trivially destructible");
static_assert(sizeof(unsigned) == sizeof(uint32_t),
              "unsigned generation parameter must be 32-bit");

#if defined(__SANITIZE_THREAD__)
#define UORB_TSAN_ENABLED 1
#elif defined(__has_feature)
#if __has_feature(thread_sanitizer)
#define UORB_TSAN_ENABLED 1
#else
#define UORB_TSAN_ENABLED 0
#endif
#else
#define UORB_TSAN_ENABLED 0
#endif

#ifndef UORB_WAIT_STRIPES
#if UINTPTR_MAX <= 0xFFFFFFFFu
#define UORB_WAIT_STRIPES 1u
#else
#define UORB_WAIT_STRIPES 4u
#endif
#endif

namespace {

pthread_once_t g_wait_stripes_once = PTHREAD_ONCE_INIT;
pthread_mutex_t g_wait_stripes[UORB_WAIT_STRIPES];

void InitWaitStripes() {
  for (size_t i = 0u; i < UORB_WAIT_STRIPES; ++i) {
    uorb::base::InitMutexPI(&g_wait_stripes[i]);
  }
}

size_t WaitStripeIdx(const uorb::DeviceNode *node) {
  return (UORB_WAIT_STRIPES <= 1u)
             ? 0u
             : ((reinterpret_cast<uintptr_t>(node) >> 4u) % UORB_WAIT_STRIPES);
}

void WaitStripeLock(const uorb::DeviceNode *node) {
  (void)pthread_once(&g_wait_stripes_once, InitWaitStripes);
  pthread_mutex_lock(&g_wait_stripes[WaitStripeIdx(node)]);
}

void WaitStripeUnlock(const uorb::DeviceNode *node) {
  pthread_mutex_unlock(&g_wait_stripes[WaitStripeIdx(node)]);
}

inline uint16_t NormalizeQueueSize(uint16_t q) {
  return (q == 0u) ? 1u : q;
}

inline bool IsPowerOfTwo(uint32_t v) {
  return (v != 0u) && ((v & (v - 1u)) == 0u);
}

inline void WritePayload(uint8_t *dst, const void *src, size_t byte_size) {
#if UORB_TSAN_ENABLED
  auto *dst_words = reinterpret_cast<std::atomic<size_t> *>(dst);
  const auto *bytes = static_cast<const uint8_t *>(src);
  const size_t full_words = byte_size / sizeof(size_t);
  for (size_t i = 0; i < full_words; ++i) {
    size_t w;
    std::memcpy(&w, bytes + i * sizeof(size_t), sizeof(size_t));
    dst_words[i].store(w, std::memory_order_relaxed);
  }
  const size_t rem = byte_size % sizeof(size_t);
  if (rem > 0) {
    size_t w = 0;
    std::memcpy(&w, bytes + full_words * sizeof(size_t), rem);
    dst_words[full_words].store(w, std::memory_order_relaxed);
  }
#else
  if (byte_size > 0u) {
    std::memcpy(dst, src, byte_size);
  }
#endif
}

inline void ReadPayload(void *dst, const uint8_t *src, size_t byte_size) {
#if UORB_TSAN_ENABLED
  const auto *src_words = reinterpret_cast<const std::atomic<size_t> *>(src);
  auto *bytes = static_cast<uint8_t *>(dst);
  const size_t full_words = byte_size / sizeof(size_t);
  for (size_t i = 0; i < full_words; ++i) {
    const size_t w = src_words[i].load(std::memory_order_relaxed);
    std::memcpy(bytes + i * sizeof(size_t), &w, sizeof(size_t));
  }
  const size_t rem = byte_size % sizeof(size_t);
  if (rem > 0) {
    const size_t w = src_words[full_words].load(std::memory_order_relaxed);
    std::memcpy(bytes + full_words * sizeof(size_t), &w, rem);
  }
#else
  if (byte_size > 0u) {
    std::memcpy(dst, src, byte_size);
  }
#endif
}

inline uint32_t SeqlockReadBarrier(const std::atomic<uint32_t> &a) {
#if UORB_TSAN_ENABLED
  return a.load(std::memory_order_seq_cst);
#else
  std::atomic_thread_fence(std::memory_order_acquire);
  return a.load(std::memory_order_relaxed);
#endif
}

}  // namespace

uorb::DeviceNode::DeviceNode(const struct orb_metadata &meta, uint8_t instance)
    : meta_(meta),
      physical_slots_(NormalizeQueueSize(meta.o_queue_size) == 1u
                          ? 2u
                          : static_cast<uint32_t>(NormalizeQueueSize(meta.o_queue_size))),
      physical_mask_(IsPowerOfTwo(physical_slots_) ? (physical_slots_ - 1u) : 0u),
      gen_mod_((NormalizeQueueSize(meta.o_queue_size) == 1u || IsPowerOfTwo(physical_slots_))
                   ? 0u
                   : ((0x7FFFFFFFu / physical_slots_) * physical_slots_)),
      payload_words_(meta.o_size == 0u
                         ? 1u
                         : ((static_cast<size_t>(meta.o_size) + sizeof(size_t) - 1u) / sizeof(size_t))),
      slot_stride_(payload_words_ * sizeof(size_t)),
      seq_offset_(static_cast<size_t>(physical_slots_) * slot_stride_),
      item_size_(meta.o_size),
      queue_size_(NormalizeQueueSize(meta.o_queue_size)),
      instance_(instance) {}

uorb::DeviceNode::~DeviceNode() {
  base::Allocator::Free(buffer_.load(std::memory_order_relaxed));
  base::Allocator::Free(loan_buffer_.load(std::memory_order_relaxed));
}

void uorb::DeviceNode::StoreLastPublishTime(uint64_t ts) {
#if UINTPTR_MAX > 0xFFFFFFFFu
  last_publish_time_us_.store(ts, std::memory_order_release);
#else
  const uint32_t seq = last_pub_time_seq_.load(std::memory_order_relaxed);
  last_pub_time_seq_.store(seq + 1u, std::memory_order_relaxed);
  std::atomic_thread_fence(std::memory_order_release);
  last_pub_time_lo_.store(static_cast<uint32_t>(ts), std::memory_order_relaxed);
  last_pub_time_hi_.store(static_cast<uint32_t>(ts >> 32u), std::memory_order_relaxed);
  last_pub_time_seq_.store(seq + 2u, std::memory_order_release);
#endif
}

uint64_t uorb::DeviceNode::LoadLastPublishTime() const {
#if UINTPTR_MAX > 0xFFFFFFFFu
  return last_publish_time_us_.load(std::memory_order_acquire);
#else
  for (;;) {
    const uint32_t s1 = last_pub_time_seq_.load(std::memory_order_acquire);
    if ((s1 & 1u) != 0u) {
      continue;
    }
    const uint32_t lo = last_pub_time_lo_.load(std::memory_order_relaxed);
    const uint32_t hi = last_pub_time_hi_.load(std::memory_order_relaxed);
    std::atomic_thread_fence(std::memory_order_acquire);
    const uint32_t s2 = last_pub_time_seq_.load(std::memory_order_relaxed);
    if (s1 == s2) {
      return (static_cast<uint64_t>(hi) << 32u) | static_cast<uint64_t>(lo);
    }
  }
#endif
}

bool uorb::DeviceNode::Copy(void *dst, unsigned *sub_generation_ptr) const {
  if (!dst || !sub_generation_ptr) {
    return false;
  }

  if (is_state_pp()) {
    for (;;) {
      const uint32_t c1 = state_ctrl_.load(std::memory_order_acquire);
      if (c1 == 0u) {
        return false;
      }
      const uint8_t *buf = buffer_.load(std::memory_order_relaxed);
      if (!buf) {
        return false;
      }
      const uint32_t idx = c1 & 1u;
      ReadPayload(dst, buf + static_cast<size_t>(idx) * slot_stride_, item_size_);
      const uint32_t c2 = SeqlockReadBarrier(state_ctrl_);
      if (c2 == c1) {
        *sub_generation_ptr = (c1 >> 1u);
        return true;
      }
    }
  }

  const uint8_t *buf = buffer_.load(std::memory_order_acquire);
  if (!buf) {
    return false;
  }

  const auto *seq_base = reinterpret_cast<const std::atomic<uint32_t> *>(buf + seq_offset_);

  bool has_conflict = false;
  uint32_t conflict_cur_gen = 0;

  for (;;) {
    const uint32_t cur_gen = generation_.load(std::memory_order_acquire);
    if (cur_gen == 0u && !has_published_.load(std::memory_order_acquire)) {
      return false;
    }

    // For queue_size == N and cur_generation == G, readable generations are [G - N, G - 1] mod gen_mod_.
    uint32_t desired_gen = *sub_generation_ptr;
    const uint32_t dist = GenDist(cur_gen, desired_gen);
    if (cur_gen == desired_gen) {
      desired_gen = GenSub(cur_gen, 1u);
    } else if (dist > queue_size_) {
      desired_gen = GenSub(cur_gen, queue_size_);
    }

    // Writer's in-progress slot aliases the oldest entry (GenDist == physical_slots_).
    // If that slot is currently mid-write for this cur_gen, advance by 1 so a
    // higher-priority reader on a single-core RTOS reads the next clean slot without spinning.
    if (has_conflict && cur_gen == conflict_cur_gen &&
        (GenDist(cur_gen, desired_gen) == physical_slots_)) {
      desired_gen = GenInc(desired_gen);
    }

    const size_t slot = GenSlot(desired_gen);

    const uint32_t expected_seq = (desired_gen << 1u) + 2u;
    const uint32_t seq1 = seq_base[slot].load(std::memory_order_acquire);
    if (seq1 != expected_seq) {
      has_conflict = (GenDist(cur_gen, desired_gen) == physical_slots_);
      conflict_cur_gen = cur_gen;
      continue;
    }

    ReadPayload(dst, buf + slot * slot_stride_, item_size_);

    const uint32_t seq2 = SeqlockReadBarrier(seq_base[slot]);
    if (seq2 != expected_seq) {
      has_conflict = (GenDist(cur_gen, desired_gen) == physical_slots_);
      conflict_cur_gen = cur_gen;
      continue;
    }

    *sub_generation_ptr = GenInc(desired_gen);
    return true;
  }
}

unsigned uorb::DeviceNode::updates_available(unsigned generation) const {
  if (is_state_pp()) {
    const uint32_t cur_gen = state_ctrl_.load(std::memory_order_seq_cst) >> 1u;
    return (cur_gen != 0u && cur_gen != generation) ? 1u : 0u;
  }
  return GenDist(generation_.load(std::memory_order_seq_cst), generation);
}

bool uorb::DeviceNode::EnsureBuffer() {
  if (buffer_.load(std::memory_order_acquire) != nullptr) {
    return true;
  }

  base::LockGuard<base::Mutex> lg(data_lock_);
  uint8_t *buf = buffer_.load(std::memory_order_relaxed);
  if (buf != nullptr) {
    return true;
  }

  const size_t total_bytes =
      is_state_pp()
          ? seq_offset_
          : (seq_offset_ + static_cast<size_t>(physical_slots_) * sizeof(std::atomic<uint32_t>));
  void *raw = base::Allocator::Alloc(total_bytes);
  if (nullptr == raw) {
    return false;
  }

  buf = static_cast<uint8_t *>(raw);
#if UORB_TSAN_ENABLED
  auto *payload_init = reinterpret_cast<std::atomic<size_t> *>(buf);
  const size_t total_payload_words = static_cast<size_t>(physical_slots_) * payload_words_;
  for (size_t i = 0; i < total_payload_words; ++i) {
    new (payload_init + i) std::atomic<size_t>(0);
  }
#else
  std::memset(buf, 0, seq_offset_);
#endif
  if (!is_state_pp()) {
    auto *seq_init = reinterpret_cast<std::atomic<uint32_t> *>(buf + seq_offset_);
    for (uint32_t i = 0; i < physical_slots_; ++i) {
      new (seq_init + i) std::atomic<uint32_t>(0);
    }
  }

  buffer_.store(buf, std::memory_order_release);
  return true;
}

orb_err uorb::DeviceNode::Loan(void **out_msg) {
  if (!out_msg) {
    return ORB_ERR_INVALID;
  }
  *out_msg = nullptr;

  if (!EnsureBuffer()) {
    return ORB_ERR_NO_MEM;
  }

  uint8_t *lbuf = loan_buffer_.load(std::memory_order_acquire);
  if (!lbuf) {
    base::LockGuard<base::Mutex> lg(data_lock_);
    lbuf = loan_buffer_.load(std::memory_order_relaxed);
    if (!lbuf) {
      void *raw = base::Allocator::Alloc(item_size_);
      if (!raw) {
        return ORB_ERR_NO_MEM;
      }
      lbuf = static_cast<uint8_t *>(raw);
      loan_buffer_.store(lbuf, std::memory_order_release);
    }
  }

  bool expected = false;
  if (!loan_in_use_.compare_exchange_strong(expected, true, std::memory_order_acq_rel)) {
    return ORB_ERR_BUSY;
  }

  std::memset(lbuf, 0, item_size_);
  *out_msg = lbuf;
  return ORB_OK;
}

orb_err uorb::DeviceNode::PublishLoaned(void *loaned_msg) {
  uint8_t *lbuf = loan_buffer_.load(std::memory_order_acquire);
  if (!loaned_msg || loaned_msg != lbuf || !loan_in_use_.load(std::memory_order_acquire)) {
    return ORB_ERR_INVALID;
  }

  const bool ok = Publish(lbuf);
  loan_in_use_.store(false, std::memory_order_release);
  return ok ? ORB_OK : ORB_ERR_NO_MEM;
}

void uorb::DeviceNode::DiscardLoan(void *loaned_msg) {
  uint8_t *lbuf = loan_buffer_.load(std::memory_order_acquire);
  if (loaned_msg && loaned_msg == lbuf) {
    loan_in_use_.store(false, std::memory_order_release);
  }
}

bool uorb::DeviceNode::Publish(const void *data) {
  if (data == nullptr) {
    return false;
  }

  if (buffer_.load(std::memory_order_acquire) == nullptr) {
    if (!EnsureBuffer()) {
      return false;
    }
  }

  {
    base::LockGuard<base::Mutex> lg(data_lock_);
    uint8_t *buf = buffer_.load(std::memory_order_relaxed);

    if (is_state_pp()) {
      const uint32_t cur = state_ctrl_.load(std::memory_order_relaxed);
      const uint32_t cur_gen = cur >> 1u;
      const uint32_t dst_idx = (cur_gen == 0u) ? 0u : (1u - (cur & 1u));
      uint32_t next_gen = (cur_gen + 1u) & kStateGenMask;
      if (next_gen == 0u) {
        next_gen = 1u;
      }

      WritePayload(buf + static_cast<size_t>(dst_idx) * slot_stride_, data, item_size_);
      StoreLastPublishTime(orb_absolute_time_us());
      state_ctrl_.store((next_gen << 1u) | dst_idx, std::memory_order_seq_cst);
    } else {
      auto *seq_base = reinterpret_cast<std::atomic<uint32_t> *>(buf + seq_offset_);

      const uint32_t cur_gen = generation_.load(std::memory_order_relaxed);
      const size_t slot = GenSlot(cur_gen);

      // Per-slot SeqLock write protocol (single writer serialized by data_lock_):
      // 1) Mark odd + release fence so no payload store precedes the odd marker.
      const uint32_t odd_seq = (cur_gen << 1u) + 1u;
      const uint32_t even_seq = (cur_gen << 1u) + 2u;
      seq_base[slot].store(odd_seq, std::memory_order_relaxed);
      std::atomic_thread_fence(std::memory_order_release);

      // 2) Write payload (memcpy in non-TSan builds, relaxed atomic words under TSan).
      WritePayload(buf + slot * slot_stride_, data, item_size_);

      // 3) Mark even with release semantics before advancing generation_.
      seq_base[slot].store(even_seq, std::memory_order_release);

      StoreLastPublishTime(orb_absolute_time_us());
      if (!has_published_.load(std::memory_order_relaxed)) {
        has_published_.store(true, std::memory_order_relaxed);
      }
      generation_.store(GenInc(cur_gen), std::memory_order_seq_cst);
    }
  }

  // Edge-triggered Dekker fast path: seq_cst load checks ARMED bit; when cleared
  // or no waiters exist, skips global stripe lock & list traversal completely.
  if ((waiters_head_.load(std::memory_order_seq_cst) & kWaitArmedBit) != 0u) {
    NotifyWaiters();
  }

  return true;
}

bool uorb::DeviceNode::RegisterWaiter(detail::WaiterEntry *entry) {
  if (!entry || !entry->source) {
    return false;
  }

  WaitStripeLock(this);
  if (entry->attached != 0u) {
    WaitStripeUnlock(this);
    return true;
  }
  const uintptr_t raw = waiters_head_.load(std::memory_order_relaxed);
  auto *head = reinterpret_cast<detail::WaiterEntry *>(raw & ~kWaitArmedBit);
  entry->prev = nullptr;
  entry->next = head;
  entry->signaled.store(0u, std::memory_order_release);
  entry->attached = 1u;
  if (head != nullptr) {
    head->prev = entry;
  }
  waiters_head_.store(reinterpret_cast<uintptr_t>(entry) | kWaitArmedBit,
                      std::memory_order_seq_cst);
  WaitStripeUnlock(this);
  return true;
}

bool uorb::DeviceNode::UnregisterWaiter(detail::WaiterEntry *entry) {
  if (!entry) {
    return false;
  }

  WaitStripeLock(this);
  if (entry->attached == 0u) {
    WaitStripeUnlock(this);
    return false;
  }

  const uintptr_t raw = waiters_head_.load(std::memory_order_relaxed);
  auto *head = reinterpret_cast<detail::WaiterEntry *>(raw & ~kWaitArmedBit);
  if (entry->prev != nullptr) {
    entry->prev->next = entry->next;
  } else if (head == entry) {
    head = entry->next;
  }
  if (entry->next != nullptr) {
    entry->next->prev = entry->prev;
  }
  entry->prev = nullptr;
  entry->next = nullptr;
  entry->signaled.store(0u, std::memory_order_relaxed);
  entry->attached = 0u;

  if (head == nullptr) {
    waiters_head_.store(0u, std::memory_order_seq_cst);
  } else {
    waiters_head_.store(reinterpret_cast<uintptr_t>(head) | kWaitArmedBit,
                        std::memory_order_seq_cst);
  }
  WaitStripeUnlock(this);
  return true;
}

void uorb::DeviceNode::RearmWaiter(detail::WaiterEntry *entry) {
  if (!entry) {
    return;
  }
  entry->signaled.store(0u, std::memory_order_seq_cst);
  if ((waiters_head_.load(std::memory_order_seq_cst) & kWaitArmedBit) == 0u) {
    waiters_head_.fetch_or(kWaitArmedBit, std::memory_order_seq_cst);
  }
}

void uorb::DeviceNode::NotifyWaiters() {
  WaitStripeLock(this);
  const uintptr_t old = waiters_head_.fetch_and(~kWaitArmedBit, std::memory_order_seq_cst);
  if ((old & kWaitArmedBit) != 0u) {
    auto *head = reinterpret_cast<detail::WaiterEntry *>(old & ~kWaitArmedBit);
    for (auto *c = head; c != nullptr; c = c->next) {
      if (c->signaled.exchange(1u, std::memory_order_seq_cst) == 0u) {
        c->source->notify_waiters();
      }
    }
  }
  WaitStripeUnlock(this);
}

void uorb::DeviceNode::add_subscriber() {
  subscriber_count_.fetch_add(1, std::memory_order_relaxed);
}

void uorb::DeviceNode::remove_subscriber() {
  subscriber_count_.fetch_sub(1, std::memory_order_relaxed);
}

void uorb::DeviceNode::mark_untracked_subscriber() {
  if (!has_untracked_subscriber_.load(std::memory_order_relaxed)) {
    has_untracked_subscriber_.store(true, std::memory_order_release);
  }
}

unsigned uorb::DeviceNode::initial_generation() const {
  if (is_state_pp()) {
    return (meta_.o_durability == ORB_DURABILITY_VOLATILE)
               ? (state_ctrl_.load(std::memory_order_acquire) >> 1u)
               : 0u;
  }

  const bool published = has_published_.load(std::memory_order_acquire);
  const unsigned gen = generation_.load(std::memory_order_acquire);

  if (meta_.o_durability == ORB_DURABILITY_VOLATILE) {
    return gen;
  }

  // Durable topic: if there are any previous publications allow the subscriber to read the latest one
  return (published || gen != 0u) ? GenSub(gen, 1u) : 0u;
}

void uorb::DeviceNode::remove_publisher() {
  publisher_count_.fetch_sub(1, std::memory_order_release);
}

void uorb::DeviceNode::add_publisher() {
  publisher_count_.fetch_add(1, std::memory_order_release);
}

void uorb::DeviceNode::mark_untracked_publisher() {
  if (!has_untracked_publisher_.load(std::memory_order_relaxed)) {
    has_untracked_publisher_.store(true, std::memory_order_release);
  }
}

void uorb::DeviceNode::FillStatus(orb_status *status) const {
  status->queue_size = queue_size_;
  status->subscriber_count = subscriber_count();
  status->has_untracked_subscriber = has_untracked_subscriber_.load(std::memory_order_acquire);
  status->publisher_count = publisher_count();
  status->has_untracked_publisher = has_untracked_publisher_.load(std::memory_order_acquire);
  status->latest_data_index = is_state_pp()
                                  ? (state_ctrl_.load(std::memory_order_acquire) >> 1u)
                                  : generation_.load(std::memory_order_acquire);
  status->last_publish_time_us = LoadLastPublishTime();
}
