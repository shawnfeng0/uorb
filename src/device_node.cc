#include "device_node.h"

#include <pthread.h>
#include <sched.h>
#include <time.h>

#include <cstring>
#include <new>
#include <type_traits>

#include "base/mutex.h"

static_assert(sizeof(std::atomic<uint32_t>) == sizeof(uint32_t),
              "uorb requires 4-byte lock-free std::atomic<uint32_t>");
static_assert(alignof(std::atomic<uint32_t>) == alignof(uint32_t),
              "uorb requires 4-byte aligned std::atomic<uint32_t>");
static_assert(std::is_trivially_destructible<std::atomic<uint32_t>>::value,
              "atomic<uint32_t> must be trivially destructible");
static_assert(sizeof(unsigned) == sizeof(uint32_t),
              "unsigned generation parameter must be 32-bit");
static_assert(sizeof(uorb::DeviceNode) % alignof(std::atomic<uint32_t>) == 0u,
              "trailing ring buffer must be 4-byte aligned for atomic word access");
static_assert(alignof(uorb::DeviceNode) >= alignof(std::atomic<uint32_t>),
              "DeviceNode alignment must preserve 4-byte alignment for trailing ring buffer");
#if UORB_ENABLE_PUBLISH_TIMESTAMP
static_assert(sizeof(uorb::DeviceNode) <= (UINTPTR_MAX > 0xFFFFFFFFu ? 40u : 28u),
              "DeviceNode size regression with timestamps enabled");
#else
static_assert(sizeof(uorb::DeviceNode) <= (UINTPTR_MAX > 0xFFFFFFFFu ? 32u : 20u),
              "DeviceNode size regression with timestamps disabled");
#endif
static_assert(sizeof(orb_metadata) <= (UINTPTR_MAX > 0xFFFFFFFFu ? 40u : 24u),
              "orb_metadata size regression");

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

inline void WritePayload(uint8_t *dst, const void *src, size_t byte_size) {
#if UORB_TSAN_ENABLED
  auto *dst_words = reinterpret_cast<std::atomic<uint32_t> *>(dst);
  const auto *bytes = static_cast<const uint8_t *>(src);
  const size_t full_words = byte_size / sizeof(uint32_t);
  for (size_t i = 0; i < full_words; ++i) {
    uint32_t w;
    std::memcpy(&w, bytes + i * sizeof(uint32_t), sizeof(uint32_t));
    dst_words[i].store(w, std::memory_order_relaxed);
  }
  const size_t rem = byte_size % sizeof(uint32_t);
  if (rem > 0) {
    uint32_t w = 0;
    std::memcpy(&w, bytes + full_words * sizeof(uint32_t), rem);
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
  const auto *src_words = reinterpret_cast<const std::atomic<uint32_t> *>(src);
  auto *bytes = static_cast<uint8_t *>(dst);
  const size_t full_words = byte_size / sizeof(uint32_t);
  for (size_t i = 0; i < full_words; ++i) {
    const uint32_t w = src_words[i].load(std::memory_order_relaxed);
    std::memcpy(bytes + i * sizeof(uint32_t), &w, sizeof(uint32_t));
  }
  const size_t rem = byte_size % sizeof(uint32_t);
  if (rem > 0) {
    const uint32_t w = src_words[full_words].load(std::memory_order_relaxed);
    std::memcpy(bytes + full_words * sizeof(uint32_t), &w, rem);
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
  // acq_rel prevents both compiler sinking of earlier ReadPayload() loads past
  // the fence and CPU reordering of the subsequent load ahead of them (dmb ish
  // on ARM64, dmb sy on Cortex-M3, 0 instructions on x86-64).
  std::atomic_thread_fence(std::memory_order_acq_rel);
  return a.load(std::memory_order_relaxed);
#endif
}

constexpr uint32_t kBytesHdrShift = 30u;
constexpr uint32_t kBytesHdrTagMask = 0x3u << kBytesHdrShift;
constexpr uint32_t kBytesHdrValMask = (1u << kBytesHdrShift) - 1u;
constexpr uint32_t kBytesHdrData = 1u << kBytesHdrShift;
constexpr uint32_t kBytesHdrSkip = 2u << kBytesHdrShift;

inline uint32_t BytesHdrTag(uint32_t h) { return h & kBytesHdrTagMask; }
inline uint32_t BytesHdrVal(uint32_t h) { return h & kBytesHdrValMask; }
inline uint32_t MakeBytesHdr(uint32_t tag, uint32_t val) {
  return tag | (val & kBytesHdrValMask);
}
inline uint32_t BytesFrameStride(uint32_t payload_len) {
  return (4u + payload_len + 3u) & ~3u;
}
inline uint32_t BytesPosAdd(uint32_t p, uint32_t n, uint32_t mod) {
  const uint32_t rem = mod - p;
  return (n < rem) ? (p + n) : (n - rem);
}
inline uint32_t BytesPosDist(uint32_t head, uint32_t tail, uint32_t mod) {
  return (head >= tail) ? (head - tail) : ((mod - tail) + head);
}
inline bool BytesPosBehind(uint32_t a, uint32_t b, uint32_t mod) {
  return (a != b) && (BytesPosDist(b, a, mod) < (mod >> 1u));
}
inline uint32_t LoadBytesHdr(const uint8_t *ring, uint32_t off) {
  return reinterpret_cast<const std::atomic<uint32_t> *>(ring + off)
      ->load(std::memory_order_acquire);
}
inline void StoreBytesHdrRel(uint8_t *ring, uint32_t off, uint32_t v) {
  reinterpret_cast<std::atomic<uint32_t> *>(ring + off)
      ->store(v, std::memory_order_release);
}
inline uint32_t BytesHdrStep(uint32_t h) {
  const uint32_t tag = BytesHdrTag(h);
  if (tag == kBytesHdrSkip) {
    return BytesHdrVal(h);
  }
  if (tag == kBytesHdrData) {
    return BytesFrameStride(BytesHdrVal(h));
  }
  return 0u;
}

uint32_t BytesWalkEvict(const uint8_t *ring, uint32_t ep, uint32_t wp,
                        uint32_t cap, uint32_t mod, uint32_t target_max_used) {
  uint32_t cand = ep;
  while (cand != wp && BytesPosDist(wp, cand, mod) > target_max_used) {
    const uint32_t step = BytesHdrStep(LoadBytesHdr(ring, cand % cap));
    if (step == 0u) {
      cand = wp;
      break;
    }
    const uint32_t nxt = BytesPosAdd(cand, step, mod);
    if (BytesPosBehind(wp, nxt, mod)) {
      cand = wp;
      break;
    }
    cand = nxt;
  }
  // Never leave evict_pos resting on a SKIP frame.
  while (cand != wp) {
    const uint32_t h = LoadBytesHdr(ring, cand % cap);
    if (BytesHdrTag(h) != kBytesHdrSkip) {
      break;
    }
    const uint32_t step = BytesHdrVal(h);
    if (step == 0u) {
      cand = wp;
      break;
    }
    const uint32_t nxt = BytesPosAdd(cand, step, mod);
    if (BytesPosBehind(wp, nxt, mod)) {
      cand = wp;
      break;
    }
    cand = nxt;
  }
  return cand;
}

}  // namespace

uorb::DeviceNode::DeviceNode(const struct orb_metadata &meta, uint8_t instance)
    : meta_(meta),
      packed_meta_(static_cast<uint32_t>(instance) << kInstanceShift) {
  uint8_t *buf = nullptr;
  size_t total_bytes = 0u;
  if (is_bytes()) {
    static_assert(sizeof(BytesRingHeader) % alignof(std::atomic<uint32_t>) == 0u,
                  "BytesRingHeader must preserve 4-byte alignment for trailing byte ring");
    auto *hdr = new (ring_buffer()) BytesRingHeader();
    hdr->epoch_readers[0].store(0u, std::memory_order_relaxed);
    hdr->epoch_readers[1].store(0u, std::memory_order_relaxed);
    const uint32_t cap = AlignedBytesCapacity(meta);
    hdr->cap_bytes = cap;
    hdr->pos_mod = (cap > 0u) ? ((0xFFFFFFFFu / cap) * cap) : 0u;
    hdr->unacked_evict = 0u;
    buf = bytes_ring();
    total_bytes = static_cast<size_t>(cap);
  } else {
    buf = ring_buffer();
    total_bytes = static_cast<size_t>(physical_slots()) * SlotStride(item_size());
  }
#if UORB_TSAN_ENABLED
  auto *payload_init = reinterpret_cast<std::atomic<uint32_t> *>(buf);
  const size_t total_words = total_bytes / sizeof(uint32_t);
  for (size_t i = 0; i < total_words; ++i) {
    new (payload_init + i) std::atomic<uint32_t>(0);
  }
#else
  std::memset(buf, 0, total_bytes);
#endif
}

void uorb::DeviceNode::StoreLastPublishTime(uint64_t ts) {
#if UORB_ENABLE_PUBLISH_TIMESTAMP
#if UINTPTR_MAX > 0xFFFFFFFFu
  last_publish_time_us_.store(ts, std::memory_order_release);
#else
  const uint32_t hi = static_cast<uint32_t>(ts >> 32u) & ~kTsUpdatingBit;
  const uint32_t lo = static_cast<uint32_t>(ts);
  const uint32_t old_hi = last_pub_time_hi_.load(std::memory_order_relaxed);
  if (hi == old_hi) {
    last_pub_time_lo_.store(lo, std::memory_order_release);
  } else {
    last_pub_time_hi_.store(old_hi | kTsUpdatingBit, std::memory_order_relaxed);
    std::atomic_thread_fence(std::memory_order_acq_rel);
    last_pub_time_lo_.store(lo, std::memory_order_relaxed);
    last_pub_time_hi_.store(hi, std::memory_order_release);
  }
#endif
#else
  (void)ts;
#endif
}

uint64_t uorb::DeviceNode::LoadLastPublishTime() const {
#if UORB_ENABLE_PUBLISH_TIMESTAMP
#if UINTPTR_MAX > 0xFFFFFFFFu
  return last_publish_time_us_.load(std::memory_order_acquire);
#else
  for (;;) {
    const uint32_t hi1 = last_pub_time_hi_.load(std::memory_order_acquire);
    if ((hi1 & kTsUpdatingBit) != 0u) {
      continue;
    }
    const uint32_t lo = last_pub_time_lo_.load(std::memory_order_relaxed);
    std::atomic_thread_fence(std::memory_order_acq_rel);
    const uint32_t hi2 = last_pub_time_hi_.load(std::memory_order_relaxed);
    if (hi1 == hi2) {
      return (static_cast<uint64_t>(hi1) << 32u) | static_cast<uint64_t>(lo);
    }
  }
#endif
#else
  return 0u;
#endif
}

bool uorb::DeviceNode::Copy(void *dst, unsigned *sub_generation_ptr) const {
  if (!dst || !sub_generation_ptr || is_bytes()) {
    return false;
  }

  const uint8_t *buf = ring_buffer();
  const uint16_t item_sz = item_size();
  const uint16_t q = queue_size();
  const size_t stride = SlotStride(item_sz);

  if (q == 1u) {
    for (;;) {
      const uint32_t c1 = ctrl_.load(std::memory_order_acquire);
      const uint32_t gen1 = c1 >> kStateGenShift;
      if (gen1 == 0u) {
        return false;
      }
      const uint32_t idx = c1 & kStateActiveMask;
      ReadPayload(dst, buf + static_cast<size_t>(idx) * stride, item_sz);
      const uint32_t c2 = SeqlockReadBarrier(ctrl_);
      if ((c2 >> kStateGenShift) == gen1) {
        *sub_generation_ptr = gen1;
        return true;
      }
    }
  }

  const uint32_t q32 = static_cast<uint32_t>(q);
  const uint32_t mod = ComputeGenMod(q32);
  for (;;) {
    const uint32_t ctrl1 = ctrl_.load(std::memory_order_acquire);
    const uint32_t c1 = ctrl1 >> kQueueGenShift;
    if (c1 == 0u && (packed_meta_.load(std::memory_order_acquire) & kFlagPublished) == 0u) {
      return false;
    }
    const uint32_t w1 = ((ctrl1 & kQueueWritingBit) != 0u) ? GenInc(c1, mod) : c1;

    // For queue_size == N and commit_gen == c1, committed slots span [c1 - N, c1 - 1] mod mod.
    uint32_t desired_gen = *sub_generation_ptr;
    const uint32_t dist_c = GenDist(c1, desired_gen, mod);
    if (dist_c == 0u) {
      desired_gen = GenSub(c1, 1u, mod);
    } else if (dist_c > q32) {
      desired_gen = GenSub(c1, q32, mod);
    }

    // Single-core RTOS preemption skip: if the oldest slot is currently mid-write
    // (w1 advanced past desired_gen + queue_size), jump straight to the next clean slot.
    if (GenDist(w1, desired_gen, mod) > q32) {
      desired_gen = GenSub(w1, q32, mod);
    }

    const size_t slot = GenSlot(desired_gen, q32, mod);
    ReadPayload(dst, buf + slot * stride, item_sz);

    const uint32_t ctrl2 = SeqlockReadBarrier(ctrl_);
    const uint32_t c2 = ctrl2 >> kQueueGenShift;
    const uint32_t w2 = ((ctrl2 & kQueueWritingBit) != 0u) ? GenInc(c2, mod) : c2;
    const uint32_t dist_w2 = GenDist(w2, desired_gen, mod);
    if (dist_w2 == 0u || dist_w2 > q32) {
      continue;
    }

    *sub_generation_ptr = GenInc(desired_gen, mod);
    return true;
  }
}

unsigned uorb::DeviceNode::updates_available(unsigned generation) const {
  if (is_bytes()) {
    const BytesRingHeader *hdr = bytes_header();
    const uint32_t mod = hdr->pos_mod;
    const uint32_t ep = hdr->evict_probe_pos.load(std::memory_order_seq_cst);
    const uint32_t wp = hdr->write_pos.load(std::memory_order_seq_cst);
    uint32_t pos = generation;
    if (BytesPosBehind(pos, ep, mod)) {
      pos = ep;
    }
    return (pos != wp && BytesPosBehind(pos, wp, mod)) ? BytesPosDist(wp, pos, mod) : 0u;
  }
  const uint16_t q = queue_size();
  if (q == 1u) {
    const uint32_t cur_gen = ctrl_.load(std::memory_order_seq_cst) >> kStateGenShift;
    return (cur_gen != 0u && cur_gen != generation) ? 1u : 0u;
  }
  const uint32_t mod = ComputeGenMod(static_cast<uint32_t>(q));
  return GenDist(ctrl_.load(std::memory_order_seq_cst) >> kQueueGenShift, generation, mod);
}

orb_err uorb::DeviceNode::Publish(const void *data) {
  if (data == nullptr || is_bytes()) {
    return ORB_ERR_INVALID;
  }

  uint8_t *buf = ring_buffer();
  const uint16_t item_sz = item_size();
  const uint16_t q = queue_size();
  const size_t stride = SlotStride(item_sz);

  if (q == 1u) {
    uint32_t cur = ctrl_.load(std::memory_order_acquire);
    for (;;) {
      if ((cur & kStateWritingBit) != 0u) {
        return ORB_ERR_BUSY;
      }
      if (ctrl_.compare_exchange_weak(cur, cur | kStateWritingBit,
                                      std::memory_order_acq_rel,
                                      std::memory_order_relaxed)) {
        break;
      }
    }

    const uint32_t cur_gen = cur >> kStateGenShift;
    const uint32_t dst_idx = (cur_gen == 0u) ? 0u : (1u - (cur & kStateActiveMask));
    uint32_t next_gen = (cur_gen + 1u) & kStateGenMask;
    if (next_gen == 0u) {
      next_gen = 1u;
    }

    WritePayload(buf + static_cast<size_t>(dst_idx) * stride, data, item_sz);
#if UORB_ENABLE_PUBLISH_TIMESTAMP
    StoreLastPublishTime(orb_absolute_time_us());
#endif
    ctrl_.store((next_gen << kStateGenShift) | dst_idx, std::memory_order_seq_cst);
  } else {
    uint32_t cur = ctrl_.load(std::memory_order_acquire);
    for (;;) {
      if ((cur & kQueueWritingBit) != 0u) {
        return ORB_ERR_BUSY;
      }
      if (ctrl_.compare_exchange_weak(cur, cur | kQueueWritingBit,
                                      std::memory_order_acq_rel,
                                      std::memory_order_relaxed)) {
        break;
      }
    }
    // Seqlock write-begin barrier: on weak-memory CPUs (ARM64 LL/SC & LSE),
    // the store-release part of CAS does not order subsequent plain memcpy
    // stores (WritePayload) after visibility of kQueueWritingBit.
    std::atomic_thread_fence(std::memory_order_acq_rel);

    const uint32_t q32 = static_cast<uint32_t>(q);
    const uint32_t mod = ComputeGenMod(q32);
    const uint32_t cur_gen = cur >> kQueueGenShift;
    const size_t slot = GenSlot(cur_gen, q32, mod);

    WritePayload(buf + slot * stride, data, item_sz);
#if UORB_ENABLE_PUBLISH_TIMESTAMP
    StoreLastPublishTime(orb_absolute_time_us());
#endif
    ctrl_.store(GenInc(cur_gen, mod) << kQueueGenShift, std::memory_order_seq_cst);

    // Set kFlagPublished strictly AFTER ctrl_ advances off 0 so a reader seeing
    // c1 == 0 during the very first publish never mistakes it for a wrap-around.
    if ((packed_meta_.load(std::memory_order_relaxed) & kFlagPublished) == 0u) {
      packed_meta_.fetch_or(kFlagPublished, std::memory_order_release);
    }
  }

  // Edge-triggered Dekker fast path: seq_cst load checks ARMED bit; when cleared
  // or no waiters exist, skips global stripe lock & list traversal completely.
  if ((waiters_head_.load(std::memory_order_seq_cst) & kWaitArmedBit) != 0u) {
    NotifyWaiters();
  }

  return ORB_OK;
}

void uorb::DeviceNode::BytesReserveLocked(BytesRingHeader *hdr, uint32_t fb, bool for_loan,
                                          uint32_t *out_frame_pos, uint32_t *out_skip_pos,
                                          uint32_t *out_skip_len) {
  uint8_t *ring = bytes_ring();
  const uint32_t cap = hdr->cap_bytes;
  const uint32_t mod = hdr->pos_mod;
  const uint32_t wp = hdr->write_pos.load(std::memory_order_relaxed);
  const uint32_t ep = hdr->evict_pos.load(std::memory_order_relaxed);
  const uint32_t off_w = wp % cap;
  const uint32_t to_end = cap - off_w;
  bool evicted = false;
  bool probe_updated = false;

  if (fb <= to_end) {
    const uint32_t new_ep = BytesWalkEvict(ring, ep, wp, cap, mod, cap - fb);
    if (new_ep != ep) {
      evicted = true;
      probe_updated = true;
      hdr->evict_probe_pos.store(new_ep, std::memory_order_seq_cst);
      hdr->evict_pos.store(new_ep, std::memory_order_release);
    }
    *out_frame_pos = wp;
    *out_skip_pos = 0u;
    *out_skip_len = 0u;
  } else if (to_end + fb <= cap) {
    const uint32_t new_ep = BytesWalkEvict(ring, ep, wp, cap, mod, cap - (to_end + fb));
    if (new_ep == wp) {
      // Ring emptied: fast-forward directly to offset 0 instead of emitting a SKIP frame.
      const uint32_t zero_pos = BytesPosAdd(wp, to_end, mod);
      evicted = (ep != wp);
      probe_updated = true;
      hdr->evict_probe_pos.store(zero_pos, std::memory_order_seq_cst);
      hdr->write_pos.store(zero_pos, std::memory_order_release);
      hdr->evict_pos.store(zero_pos, std::memory_order_release);
      *out_frame_pos = zero_pos;
      *out_skip_pos = 0u;
      *out_skip_len = 0u;
    } else {
      if (new_ep != ep) {
        evicted = true;
        probe_updated = true;
        hdr->evict_probe_pos.store(new_ep, std::memory_order_seq_cst);
        hdr->evict_pos.store(new_ep, std::memory_order_release);
      }
      *out_frame_pos = BytesPosAdd(wp, to_end, mod);
      *out_skip_pos = wp;
      *out_skip_len = to_end;
    }
  } else {
    // Frame does not fit before end and to_end + fb > cap: evict live frames and jump to offset 0.
    const uint32_t zero_pos = BytesPosAdd(wp, to_end, mod);
    evicted = (ep != wp);
    if (ep != wp || off_w != 0u) {
      probe_updated = true;
      hdr->evict_probe_pos.store(zero_pos, std::memory_order_seq_cst);
      hdr->write_pos.store(zero_pos, std::memory_order_release);
      hdr->evict_pos.store(zero_pos, std::memory_order_release);
    }
    *out_frame_pos = zero_pos;
    *out_skip_pos = 0u;
    *out_skip_len = 0u;
  }

  if (probe_updated) {
    // Seqlock write-begin barrier: on weak-memory CPUs (ARM64/RISC-V/Cortex-M),
    // store(seq_cst)/store(release) (stlr) does not prevent subsequent plain
    // memcpy stores (WritePayload) from becoming visible before evict_probe_pos.
    std::atomic_thread_fence(std::memory_order_acq_rel);
  }

  if (for_loan) {
    if (evicted || hdr->unacked_evict != 0u) {
      // Drain in-flight CopyBytes() readers from the previous epoch so caller's plain writes
      // to loan.data have a strict happens-before edge after all evicted-region reads.
      const uint32_t old_ep = hdr->read_epoch.fetch_xor(1u, std::memory_order_seq_cst) & 1u;
      uint32_t spins = 0u;
      while (hdr->epoch_readers[old_ep].load(std::memory_order_acquire) != 0u) {
        ++spins;
        if (spins < 64u) {
          sched_yield();
        } else {
          struct timespec ts = {0, 100000};  // 100 us: avoids SCHED_FIFO priority inversion
          (void)nanosleep(&ts, nullptr);
        }
      }
      hdr->unacked_evict = 0u;
    }
  } else if (evicted) {
    hdr->unacked_evict = 1u;
  }
}

void uorb::DeviceNode::BytesCommitLocked(BytesRingHeader *hdr, uint32_t frame_pos,
                                         uint32_t skip_pos, uint32_t skip_len,
                                         uint32_t actual_len, uint32_t cur_ctrl) {
  const uint32_t cap = hdr->cap_bytes;
  const uint32_t mod = hdr->pos_mod;
  const uint32_t actual_fb = BytesFrameStride(actual_len);
  uint8_t *ring = bytes_ring();

  StoreBytesHdrRel(ring, frame_pos % cap, MakeBytesHdr(kBytesHdrData, actual_len));
  if (skip_len > 0u) {
    StoreBytesHdrRel(ring, skip_pos % cap, MakeBytesHdr(kBytesHdrSkip, skip_len));
  }
  hdr->last_frame_pos.store(frame_pos, std::memory_order_release);
  hdr->write_pos.store(BytesPosAdd(frame_pos, actual_fb, mod), std::memory_order_seq_cst);
#if UORB_ENABLE_PUBLISH_TIMESTAMP
  StoreLastPublishTime(orb_absolute_time_us());
#endif
  const uint32_t next_cnt = ((cur_ctrl >> kQueueGenShift) + 1u) & kQueueGenMask;
  ctrl_.store(next_cnt << kQueueGenShift, std::memory_order_seq_cst);
  if ((packed_meta_.load(std::memory_order_relaxed) & kFlagPublished) == 0u) {
    packed_meta_.fetch_or(kFlagPublished, std::memory_order_release);
  }
  if ((waiters_head_.load(std::memory_order_seq_cst) & kWaitArmedBit) != 0u) {
    NotifyWaiters();
  }
}

orb_err uorb::DeviceNode::PublishBytes(const void *data, size_t len) {
  if (!is_bytes() || (data == nullptr && len > 0u)) {
    return ORB_ERR_INVALID;
  }

  BytesRingHeader *hdr = bytes_header();
  const uint32_t cap = hdr->cap_bytes;
  if (len > static_cast<size_t>(cap - 4u)) {
    return ORB_ERR_SIZE;
  }

  uint32_t cur = ctrl_.load(std::memory_order_acquire);
  for (;;) {
    if ((cur & kQueueWritingBit) != 0u) {
      return ORB_ERR_BUSY;
    }
    if (ctrl_.compare_exchange_weak(cur, cur | kQueueWritingBit,
                                    std::memory_order_acq_rel,
                                    std::memory_order_relaxed)) {
      break;
    }
  }

  const uint32_t len32 = static_cast<uint32_t>(len);
  const uint32_t fb = BytesFrameStride(len32);
  uint32_t frame_pos = 0u;
  uint32_t skip_pos = 0u;
  uint32_t skip_len = 0u;
  BytesReserveLocked(hdr, fb, false, &frame_pos, &skip_pos, &skip_len);

  if (len32 > 0u) {
    WritePayload(bytes_ring() + (frame_pos % cap) + 4u, data, len32);
  }
  BytesCommitLocked(hdr, frame_pos, skip_pos, skip_len, len32, cur);
  return ORB_OK;
}

orb_err uorb::DeviceNode::LoanBytes(size_t max_len, orb_bytes_loan_t *loan) {
  if (!is_bytes() || loan == nullptr) {
    return ORB_ERR_INVALID;
  }

  BytesRingHeader *hdr = bytes_header();
  const uint32_t cap = hdr->cap_bytes;
  if (max_len > static_cast<size_t>(cap - 4u)) {
    return ORB_ERR_SIZE;
  }

  uint32_t cur = ctrl_.load(std::memory_order_acquire);
  for (;;) {
    if ((cur & kQueueWritingBit) != 0u) {
      return ORB_ERR_BUSY;
    }
    if (ctrl_.compare_exchange_weak(cur, cur | kQueueWritingBit,
                                    std::memory_order_acq_rel,
                                    std::memory_order_relaxed)) {
      break;
    }
  }

  const uint32_t max_len32 = static_cast<uint32_t>(max_len);
  const uint32_t fb = BytesFrameStride(max_len32);
  uint32_t frame_pos = 0u;
  uint32_t skip_pos = 0u;
  uint32_t skip_len = 0u;
  BytesReserveLocked(hdr, fb, true, &frame_pos, &skip_pos, &skip_len);

  loan->_dev = this;
  loan->data = bytes_ring() + (frame_pos % cap) + 4u;
  loan->capacity = max_len;
  loan->_frame_pos = frame_pos;
  loan->_skip_pos = skip_pos;
  loan->_skip_len = skip_len;
  return ORB_OK;
}

orb_err uorb::DeviceNode::LoanBytesSend(orb_bytes_loan_t *loan, size_t actual_len) {
  if (!is_bytes() || loan == nullptr || loan->_dev != this || loan->data == nullptr) {
    return ORB_ERR_INVALID;
  }
  if (actual_len > loan->capacity) {
    return ORB_ERR_SIZE;
  }

  const uint32_t cur_ctrl = ctrl_.load(std::memory_order_relaxed);
  BytesCommitLocked(bytes_header(), loan->_frame_pos, loan->_skip_pos, loan->_skip_len,
                    static_cast<uint32_t>(actual_len), cur_ctrl);
  loan->_dev = nullptr;
  loan->data = nullptr;
  loan->capacity = 0u;
  loan->_frame_pos = 0u;
  loan->_skip_pos = 0u;
  loan->_skip_len = 0u;
  return ORB_OK;
}

void uorb::DeviceNode::LoanBytesCancel(orb_bytes_loan_t *loan) {
  if (!is_bytes() || loan == nullptr || loan->_dev != this) {
    return;
  }
  ctrl_.fetch_and(~kQueueWritingBit, std::memory_order_release);
  loan->_dev = nullptr;
  loan->data = nullptr;
  loan->capacity = 0u;
  loan->_frame_pos = 0u;
  loan->_skip_pos = 0u;
  loan->_skip_len = 0u;
}

orb_err uorb::DeviceNode::CopyBytes(void *dst, size_t dst_cap, size_t *out_len,
                                    unsigned *sub_pos_ptr) const {
  if (!is_bytes() || sub_pos_ptr == nullptr || (dst == nullptr && dst_cap > 0u)) {
    return ORB_ERR_INVALID;
  }

  const BytesRingHeader *hdr = bytes_header();
  const uint8_t *ring = bytes_ring();
  const uint32_t cap = hdr->cap_bytes;
  const uint32_t mod = hdr->pos_mod;

  uint32_t ep_slot = 0u;
  for (;;) {
    ep_slot = hdr->read_epoch.load(std::memory_order_acquire) & 1u;
    hdr->epoch_readers[ep_slot].fetch_add(1u, std::memory_order_seq_cst);
    if ((hdr->read_epoch.load(std::memory_order_seq_cst) & 1u) == ep_slot) {
      break;
    }
    hdr->epoch_readers[ep_slot].fetch_sub(1u, std::memory_order_release);
  }
  struct EpochGuard {
    const BytesRingHeader *h;
    uint32_t slot;
    ~EpochGuard() { h->epoch_readers[slot].fetch_sub(1u, std::memory_order_release); }
  } guard{hdr, ep_slot};

  for (;;) {
    const uint32_t probe1 = hdr->evict_probe_pos.load(std::memory_order_acquire);
    const uint32_t wp = hdr->write_pos.load(std::memory_order_acquire);

    uint32_t pos = *sub_pos_ptr;
    if (BytesPosBehind(pos, probe1, mod)) {
      pos = probe1;
    }
    if (pos == wp || !BytesPosBehind(pos, wp, mod)) {
      *sub_pos_ptr = wp;
      return ORB_ERR_NO_ENTRY;
    }

    const uint32_t off = pos % cap;
    const uint32_t frame_hdr = LoadBytesHdr(ring, off);
    const uint32_t probe2 = SeqlockReadBarrier(hdr->evict_probe_pos);
    if (BytesPosBehind(pos, probe2, mod)) {
      continue;
    }

    const uint32_t tag = BytesHdrTag(frame_hdr);
    if (tag == kBytesHdrSkip) {
      const uint32_t skip = BytesHdrVal(frame_hdr);
      if (skip == 0u || skip > (cap - off)) {
        continue;
      }
      *sub_pos_ptr = BytesPosAdd(pos, skip, mod);
      continue;
    }
    if (tag != kBytesHdrData) {
      continue;
    }

    const uint32_t msg_len = BytesHdrVal(frame_hdr);
    if (msg_len > cap - 4u) {
      continue;
    }
    const uint32_t stride = BytesFrameStride(msg_len);
    if (stride > (cap - off)) {
      continue;
    }

    if (dst_cap < static_cast<size_t>(msg_len)) {
      *sub_pos_ptr = pos;
      if (out_len != nullptr) {
        *out_len = msg_len;
      }
      return ORB_ERR_SIZE;
    }

    if (msg_len > 0u) {
      ReadPayload(dst, ring + off + 4u, msg_len);
    }

    const uint32_t probe3 = SeqlockReadBarrier(hdr->evict_probe_pos);
    if (BytesPosBehind(pos, probe3, mod)) {
      continue;
    }

    *sub_pos_ptr = BytesPosAdd(pos, stride, mod);
    if (out_len != nullptr) {
      *out_len = msg_len;
    }
    return ORB_OK;
  }
}

bool uorb::DeviceNode::RegisterWaiter(detail::WaiterEntry *entry) {
  if (!entry) {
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
        c->notify_waiters();
      }
    }
  }
  WaitStripeUnlock(this);
}

void uorb::DeviceNode::add_subscriber() {
  packed_meta_.fetch_add(kSubCountUnit, std::memory_order_relaxed);
}

void uorb::DeviceNode::remove_subscriber() {
  packed_meta_.fetch_sub(kSubCountUnit, std::memory_order_relaxed);
}

void uorb::DeviceNode::mark_untracked_subscriber() {
  if ((packed_meta_.load(std::memory_order_relaxed) & kFlagUntrackedSub) == 0u) {
    packed_meta_.fetch_or(kFlagUntrackedSub, std::memory_order_release);
  }
}

unsigned uorb::DeviceNode::initial_generation() const {
  if (is_bytes()) {
    const BytesRingHeader *hdr = bytes_header();
    const uint32_t wp = hdr->write_pos.load(std::memory_order_acquire);
    if (meta_.o_durability == ORB_DURABILITY_VOLATILE) {
      return wp;
    }
    const bool published = (packed_meta_.load(std::memory_order_acquire) & kFlagPublished) != 0u;
    if (!published) {
      return 0u;
    }
    const uint32_t ep = hdr->evict_probe_pos.load(std::memory_order_acquire);
    const uint32_t lfp = hdr->last_frame_pos.load(std::memory_order_acquire);
    if (ep == wp || BytesPosBehind(lfp, ep, hdr->pos_mod)) {
      return wp;
    }
    return lfp;
  }

  const uint16_t q = queue_size();
  if (q == 1u) {
    return (meta_.o_durability == ORB_DURABILITY_VOLATILE)
               ? (ctrl_.load(std::memory_order_acquire) >> kStateGenShift)
               : 0u;
  }

  const bool published = (packed_meta_.load(std::memory_order_acquire) & kFlagPublished) != 0u;
  const unsigned gen = ctrl_.load(std::memory_order_acquire) >> kQueueGenShift;

  if (meta_.o_durability == ORB_DURABILITY_VOLATILE) {
    return gen;
  }

  // Durable topic: if there are any previous publications allow the subscriber to read the latest one
  const uint32_t mod = ComputeGenMod(static_cast<uint32_t>(q));
  return (published || gen != 0u) ? GenSub(gen, 1u, mod) : 0u;
}

void uorb::DeviceNode::remove_publisher() {
  packed_meta_.fetch_sub(kPubCountUnit, std::memory_order_release);
}

void uorb::DeviceNode::add_publisher() {
  packed_meta_.fetch_add(kPubCountUnit, std::memory_order_release);
}

void uorb::DeviceNode::mark_untracked_publisher() {
  if ((packed_meta_.load(std::memory_order_relaxed) & kFlagUntrackedPub) == 0u) {
    packed_meta_.fetch_or(kFlagUntrackedPub, std::memory_order_release);
  }
}

void uorb::DeviceNode::FillStatus(orb_status *status) const {
  const uint32_t pm = packed_meta_.load(std::memory_order_acquire);
  const uint32_t sub = (pm >> kSubCountShift) & kCountFieldMask;
  const uint32_t pub = (pm >> kPubCountShift) & kCountFieldMask;
  if (is_bytes()) {
    const uint32_t cap = bytes_header()->cap_bytes;
    status->queue_size = static_cast<uint16_t>(cap > 0xFFFFu ? 0xFFFFu : cap);
    status->latest_data_index = ctrl_.load(std::memory_order_acquire) >> kQueueGenShift;
  } else {
    const uint16_t q = queue_size();
    status->queue_size = q;
    status->latest_data_index = (q == 1u)
                                    ? (ctrl_.load(std::memory_order_acquire) >> kStateGenShift)
                                    : (ctrl_.load(std::memory_order_acquire) >> kQueueGenShift);
  }
  status->subscriber_count = static_cast<uint8_t>(sub > kMaxCounterValue ? kMaxCounterValue : sub);
  status->has_untracked_subscriber = (pm & kFlagUntrackedSub) != 0u;
  status->publisher_count = static_cast<uint8_t>(pub > kMaxCounterValue ? kMaxCounterValue : pub);
  status->has_untracked_publisher = (pm & kFlagUntrackedPub) != 0u;
  status->last_publish_time_us = LoadLastPublishTime();
}
