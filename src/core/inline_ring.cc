#include <umx/inline_ring.h>

#include <string.h>

#include "core/consumer_table.h"

#if defined(__SANITIZE_THREAD__)
#define UMX_TSAN_ACTIVE 1
#elif defined(__has_feature)
#if __has_feature(thread_sanitizer)
#define UMX_TSAN_ACTIVE 1
#endif
#endif

namespace umx {

namespace {

constexpr uint32_t kMaxQueueDepth = 65536u;
constexpr uint32_t kRingHeaderBytes =
    sizeof(ChannelContractHeader) + sizeof(ChannelHotHeader);
#if UMX_ENABLE_SHM
// Fallback timeout ONLY if a cross-process writer was SIGKILLed in the 3-instruction
// window between `write_seq.fetch_add(1)` and storing `kSlotWriting`.
constexpr uint64_t kOrphanPreWriteTimeoutNs = 2000ULL * pal::kNsPerMs;
#endif

struct InlineSlotHeader {
  std::atomic<uint32_t> slot_tag;      // +0:  (seq30 << 2) | state2
  std::atomic<uint32_t> epoch;         // +4:  epoch when written
  std::atomic<uint32_t> pub_ns_lo;     // +8:  published_ns low 32
  std::atomic<uint32_t> pub_ns_hi;     // +12: published_ns high 32
  std::atomic<uint32_t> stamp_ns_lo;   // +16: stamp_ns low 32
  std::atomic<uint32_t> stamp_ns_hi;   // +20: stamp_ns high 32
  std::atomic<uint32_t> source_id;     // +24: publisher source_id
  std::atomic<uint32_t> flags;         // +28: 16-bit sample flags
  std::atomic<uint32_t> writer_pid;    // +32: OS PID for deterministic SIGKILL probe
  std::atomic<uint32_t> consumed_mark; // +36: (seq30 << 1) | 1 once consumed by >= 1 reader
};

static_assert(sizeof(InlineSlotHeader) == 40,
              "InlineSlotHeader must be exactly 40 bytes");

inline constexpr uint32_t MakeConsumedMark(uint32_t seq30) noexcept {
  return ((seq30 & detail::kSeqMask) << 1u) | 1u;
}

constexpr bool IsPowerOfTwo(uint32_t v) noexcept {
  return v != 0u && (v & (v - 1u)) == 0u;
}

uint32_t RoundUpPow2(uint32_t v) noexcept {
  if (v <= 1u) return 1u;
  --v;
  v |= v >> 1u;
  v |= v >> 2u;
  v |= v >> 4u;
  v |= v >> 8u;
  v |= v >> 16u;
  return v + 1u;
}

size_t AlignUp(size_t val, size_t align) noexcept {
  return (val + (align - 1u)) & ~(align - 1u);
}

bool ComputeGeometry(const InlineRingConfig &cfg, uint32_t *out_qdepth,
                     uint32_t *out_phys_slots, uint32_t *out_consumer_slots,
                     uint32_t *out_ring_off, uint32_t *out_payload_off,
                     uint32_t *out_stride, size_t *out_total) noexcept {
  if (cfg.payload_size == 0u || cfg.payload_size > (64u * 1024u * 1024u)) {
    return false;
  }
  if (!IsPowerOfTwo(cfg.payload_align) || cfg.payload_align > 128u) {
    return false;
  }
  if (cfg.queue_depth == 0u || cfg.queue_depth > kMaxQueueDepth) {
    return false;
  }

  const uint32_t consumer_slots =
      (cfg.max_tracked_consumers == 0u)
          ? static_cast<uint32_t>(kDefaultTrackedConsumers)
          : cfg.max_tracked_consumers;
  if (consumer_slots == 0u || consumer_slots > kMaxTrackedConsumers) {
    return false;
  }

  const uint32_t qdepth = RoundUpPow2(cfg.queue_depth);
  // Allocate 2x physical slots so OverwriteOldest writers never collide with
  // active readers inside [w - qdepth, w - 1] and strict late joiners retain
  // full lossless headroom.
  const uint32_t phys_slots = qdepth * 2u;

  const size_t consumer_bytes =
      static_cast<size_t>(consumer_slots) * sizeof(ConsumerEntry);
  const size_t ring_off = kRingHeaderBytes + consumer_bytes;

  const size_t eff_align =
      cfg.payload_align < 4u ? size_t{4} : static_cast<size_t>(cfg.payload_align);
  const size_t payload_off = AlignUp(sizeof(InlineSlotHeader), eff_align);
  const size_t payload_words_bytes = AlignUp(cfg.payload_size, sizeof(uint32_t));
  const size_t slot_align = eff_align < 8u ? size_t{8} : eff_align;
  const size_t stride = AlignUp(payload_off + payload_words_bytes, slot_align);

  if (stride > UINT32_MAX / phys_slots) {
    return false;
  }
  const size_t slots_bytes = stride * static_cast<size_t>(phys_slots);
  if (slots_bytes > SIZE_MAX - ring_off) {
    return false;
  }

  *out_qdepth = qdepth;
  *out_phys_slots = phys_slots;
  *out_consumer_slots = consumer_slots;
  *out_ring_off = static_cast<uint32_t>(ring_off);
  *out_payload_off = static_cast<uint32_t>(payload_off);
  *out_stride = static_cast<uint32_t>(stride);
  *out_total = ring_off + slots_bytes;
  return true;
}

/// TSan-clean 32-bit relaxed atomic word copy using __atomic_* builtins
/// (Cortex-M3 safe: zero 64-bit atomics; clean raw-byte lifetime semantics).
void WritePayloadAtomic(uint8_t *dst_bytes, const void *src,
                        uint32_t len) noexcept {
  auto *dst_words = reinterpret_cast<uint32_t *>(dst_bytes);
  const auto *bytes = static_cast<const uint8_t *>(src);
  const uint32_t full_words = len >> 2u;
  for (uint32_t i = 0; i < full_words; ++i) {
    uint32_t w = 0u;
    ::memcpy(&w, bytes + (static_cast<size_t>(i) << 2u), sizeof(uint32_t));
#if defined(__GNUC__) || defined(__clang__)
    __atomic_store_n(dst_words + i, w, __ATOMIC_RELAXED);
#else
    reinterpret_cast<std::atomic<uint32_t> *>(dst_words + i)
        ->store(w, std::memory_order_relaxed);
#endif
  }
  const uint32_t rem = len & 3u;
  if (rem != 0u) {
    uint32_t tail = 0u;
    ::memcpy(&tail, bytes + (static_cast<size_t>(full_words) << 2u), rem);
#if defined(__GNUC__) || defined(__clang__)
    __atomic_store_n(dst_words + full_words, tail, __ATOMIC_RELAXED);
#else
    reinterpret_cast<std::atomic<uint32_t> *>(dst_words + full_words)
        ->store(tail, std::memory_order_relaxed);
#endif
  }
}

void ReadPayloadAtomic(void *dst, const uint8_t *src_bytes,
                       uint32_t len) noexcept {
  const auto *src_words = reinterpret_cast<const uint32_t *>(src_bytes);
  auto *bytes = static_cast<uint8_t *>(dst);
  const uint32_t full_words = len >> 2u;
  for (uint32_t i = 0; i < full_words; ++i) {
#if defined(__GNUC__) || defined(__clang__)
    const uint32_t w = __atomic_load_n(src_words + i, __ATOMIC_RELAXED);
#else
    const uint32_t w =
        reinterpret_cast<const std::atomic<uint32_t> *>(src_words + i)
            ->load(std::memory_order_relaxed);
#endif
    ::memcpy(bytes + (static_cast<size_t>(i) << 2u), &w, sizeof(uint32_t));
  }
  const uint32_t rem = len & 3u;
  if (rem != 0u) {
#if defined(__GNUC__) || defined(__clang__)
    const uint32_t tail =
        __atomic_load_n(src_words + full_words, __ATOMIC_RELAXED);
#else
    const uint32_t tail =
        reinterpret_cast<const std::atomic<uint32_t> *>(src_words + full_words)
            ->load(std::memory_order_relaxed);
#endif
    ::memcpy(bytes + (static_cast<size_t>(full_words) << 2u), &tail, rem);
  }
}

void ZeroPayloadAtomic(uint8_t *dst_bytes, uint32_t len) noexcept {
  auto *dst_words = reinterpret_cast<uint32_t *>(dst_bytes);
  const size_t words = AlignUp(len, sizeof(uint32_t)) / sizeof(uint32_t);
  for (size_t i = 0; i < words; ++i) {
#if defined(__GNUC__) || defined(__clang__)
    __atomic_store_n(dst_words + i, 0u, __ATOMIC_RELAXED);
#else
    reinterpret_cast<std::atomic<uint32_t> *>(dst_words + i)
        ->store(0u, std::memory_order_relaxed);
#endif
  }
}

bool VerifySlotTagAfterRead(const InlineSlotHeader *hdr,
                            uint32_t expected_tag) noexcept {
#if defined(UMX_TSAN_ACTIVE)
  return hdr->slot_tag.load(std::memory_order_acquire) == expected_tag;
#else
  std::atomic_signal_fence(std::memory_order_acq_rel);
  std::atomic_thread_fence(std::memory_order_acquire);
  return hdr->slot_tag.load(std::memory_order_relaxed) == expected_tag;
#endif
}

void StoreSlotEnvelope(InlineSlotHeader *hdr, uint32_t epoch, uint64_t pub_ns,
                       uint64_t stamp_ns, uint32_t source_id,
                       uint16_t flags) noexcept {
  hdr->epoch.store(epoch, std::memory_order_relaxed);
  hdr->pub_ns_lo.store(static_cast<uint32_t>(pub_ns), std::memory_order_relaxed);
  hdr->pub_ns_hi.store(static_cast<uint32_t>(pub_ns >> 32u),
                       std::memory_order_relaxed);
  hdr->stamp_ns_lo.store(static_cast<uint32_t>(stamp_ns),
                         std::memory_order_relaxed);
  hdr->stamp_ns_hi.store(static_cast<uint32_t>(stamp_ns >> 32u),
                         std::memory_order_relaxed);
  hdr->source_id.store(source_id, std::memory_order_relaxed);
  hdr->flags.store(static_cast<uint32_t>(flags), std::memory_order_relaxed);
  hdr->consumed_mark.store(0u, std::memory_order_relaxed);
}

void LoadSlotEnvelope(const InlineSlotHeader *hdr, uint32_t seq,
                      uint32_t payload_size, SampleMeta *meta) noexcept {
  if (!meta) return;
  const uint64_t pub_lo = hdr->pub_ns_lo.load(std::memory_order_relaxed);
  const uint64_t pub_hi = hdr->pub_ns_hi.load(std::memory_order_relaxed);
  const uint64_t st_lo = hdr->stamp_ns_lo.load(std::memory_order_relaxed);
  const uint64_t st_hi = hdr->stamp_ns_hi.load(std::memory_order_relaxed);

  meta->seq = seq;
  meta->epoch = hdr->epoch.load(std::memory_order_relaxed);
  meta->published_ns = (pub_hi << 32u) | pub_lo;
  meta->stamp_ns = (st_hi << 32u) | st_lo;
  meta->source_id = hdr->source_id.load(std::memory_order_relaxed);
  meta->payload_len = payload_size;
  meta->flags = static_cast<uint16_t>(hdr->flags.load(std::memory_order_relaxed));
}

void ResetAllSlots(uint8_t *base, uint32_t ring_offset, uint32_t phys_slots,
                   uint32_t stride, uint32_t payload_off,
                   uint32_t payload_size) noexcept {
  for (uint32_t i = 0; i < phys_slots; ++i) {
    uint8_t *slot = base + ring_offset + static_cast<size_t>(i) * stride;
    auto *hdr = ::new (slot) InlineSlotHeader{};
    hdr->slot_tag.store(detail::kSlotEmpty, std::memory_order_relaxed);
    hdr->epoch.store(0u, std::memory_order_relaxed);
    hdr->pub_ns_lo.store(0u, std::memory_order_relaxed);
    hdr->pub_ns_hi.store(0u, std::memory_order_relaxed);
    hdr->stamp_ns_lo.store(0u, std::memory_order_relaxed);
    hdr->stamp_ns_hi.store(0u, std::memory_order_relaxed);
    hdr->source_id.store(0u, std::memory_order_relaxed);
    hdr->flags.store(0u, std::memory_order_relaxed);
    hdr->writer_pid.store(0u, std::memory_order_relaxed);
    hdr->consumed_mark.store(0u, std::memory_order_relaxed);

    ZeroPayloadAtomic(slot + payload_off, payload_size);
  }
}

void PublishLatestSeq(ChannelHotHeader *hot, uint32_t seq) noexcept {
  uint32_t cur = hot->latest_seq.load(std::memory_order_relaxed);
  const uint32_t prev_cnt =
      hot->published_count.load(std::memory_order_acquire);
  if (prev_cnt == 0u) {
    hot->latest_seq.store(seq, std::memory_order_release);
  } else {
    while (detail::SeqAfter(seq, cur)) {
      if (hot->latest_seq.compare_exchange_weak(cur, seq,
                                                std::memory_order_release,
                                                std::memory_order_relaxed)) {
        break;
      }
    }
  }
  hot->published_count.fetch_add(1u, std::memory_order_seq_cst);
}

}  // namespace

// ============================================================================
// InlineRing
// ============================================================================

size_t InlineRing::RequiredBytes(const InlineRingConfig &cfg) noexcept {
  uint32_t qd = 0, ps = 0, cs = 0, roff = 0, poff = 0, stride = 0;
  size_t total = 0;
  if (!ComputeGeometry(cfg, &qd, &ps, &cs, &roff, &poff, &stride, &total)) {
    return 0u;
  }
  return total;
}

umx_err InlineRing::Init(RegionView region, const InlineRingConfig &cfg,
                         bool was_abandoned) noexcept {
  if (!region.valid() ||
      (reinterpret_cast<uintptr_t>(region.data) & 63u) != 0u) {
    return UMX_ERR_INVALID;
  }

  uint32_t qdepth = 0, phys_slots = 0, consumer_slots = 0, ring_off = 0,
           payload_off = 0, stride = 0;
  size_t required = 0;
  if (!ComputeGeometry(cfg, &qdepth, &phys_slots, &consumer_slots, &ring_off,
                       &payload_off, &stride, &required)) {
    return UMX_ERR_INVALID;
  }
  if (region.size < required) {
    return UMX_ERR_NO_MEM;
  }

  auto *contract = reinterpret_cast<ChannelContractHeader *>(region.data);
  auto *hot = reinterpret_cast<ChannelHotHeader *>(
      region.data + sizeof(ChannelContractHeader));

  uint32_t next_epoch = 1u;
  if (was_abandoned && contract->magic == kChannelMagic &&
      contract->protocol_version == kChannelProtocolVersion &&
      hot->ready_flag.load(std::memory_order_acquire) == 1u) {
    const uint32_t prev_epoch = hot->epoch.load(std::memory_order_relaxed);
    next_epoch =
        (prev_epoch == 0u || prev_epoch == UINT32_MAX) ? 1u : (prev_epoch + 1u);
  }

  ::memset(contract, 0, sizeof(ChannelContractHeader));
  contract->magic = kChannelMagic;
  contract->protocol_version = kChannelProtocolVersion;
  contract->capability_flags = 0u;
  contract->channel_mode = static_cast<uint8_t>(ChannelMode::kInline);
  contract->encoding = static_cast<uint8_t>(cfg.encoding);
  contract->scope = static_cast<uint8_t>(cfg.scope);
  contract->overflow_policy = static_cast<uint8_t>(cfg.overflow);
  contract->durability = static_cast<uint8_t>(cfg.durability);
  contract->retention_policy = static_cast<uint8_t>(cfg.retention);
  contract->type_hash = cfg.type_hash;
  contract->payload_size = cfg.payload_size;
  contract->payload_align = cfg.payload_align;
  contract->queue_depth = qdepth;
  contract->physical_slots = phys_slots;
  contract->slot_stride = stride;
  contract->slot_payload_off = payload_off;
  contract->ring_offset = ring_off;
  contract->pool_offset = 0u;
  contract->total_bytes = static_cast<uint64_t>(required);
  contract->consumer_table_offset = kRingHeaderBytes;
  contract->consumer_table_slots = consumer_slots;

  ::new (hot) ChannelHotHeader{};
  hot->ready_flag.store(0u, std::memory_order_relaxed);
  hot->epoch.store(next_epoch, std::memory_order_relaxed);
  hot->write_seq.store(0u, std::memory_order_relaxed);
  hot->latest_seq.store(0u, std::memory_order_relaxed);
  hot->published_count.store(0u, std::memory_order_relaxed);
  hot->bell.store(0u, std::memory_order_relaxed);
  hot->waiters.store(0u, std::memory_order_relaxed);
  hot->active_pubs.store(0u, std::memory_order_relaxed);
  hot->active_subs.store(0u, std::memory_order_relaxed);
  hot->floor_seq.store(0u, std::memory_order_relaxed);
  hot->strict_mask.store(0u, std::memory_order_relaxed);
  hot->consumed_seq.store(0u, std::memory_order_relaxed);
  hot->consumer_table_lock.store(0u, std::memory_order_relaxed);

  detail::ConsumerTableInit(
      reinterpret_cast<ConsumerEntry *>(region.data + kRingHeaderBytes),
      consumer_slots);

  ResetAllSlots(region.data, ring_off, phys_slots, stride, payload_off,
                cfg.payload_size);

  hot->ready_flag.store(1u, std::memory_order_release);

  base_ = region.data;
  size_ = region.size;
  contract_ = contract;
  hot_ = hot;
  return UMX_OK;
}

umx_err InlineRing::Attach(RegionView region,
                           const InlineRingConfig &expected_cfg) noexcept {
  if (!region.valid() || region.size < kRingHeaderBytes ||
      (reinterpret_cast<uintptr_t>(region.data) & 63u) != 0u) {
    return UMX_ERR_INVALID;
  }

  const auto *contract =
      reinterpret_cast<const ChannelContractHeader *>(region.data);
  auto *hot = reinterpret_cast<ChannelHotHeader *>(
      region.data + sizeof(ChannelContractHeader));

  if (hot->ready_flag.load(std::memory_order_acquire) != 1u ||
      contract->magic != kChannelMagic) {
    return UMX_ERR_CORRUPTED;
  }
  if (contract->protocol_version != kChannelProtocolVersion) {
    return UMX_ERR_VERSION_MISMATCH;
  }
  if (contract->channel_mode != static_cast<uint8_t>(ChannelMode::kInline)) {
    return UMX_ERR_QOS_MISMATCH;
  }

  // Zero-trust bounds validation on all SHM geometry fields!
  if (!IsPowerOfTwo(contract->queue_depth) ||
      contract->queue_depth > kMaxQueueDepth ||
      !IsPowerOfTwo(contract->physical_slots) ||
      contract->physical_slots < contract->queue_depth ||
      contract->consumer_table_offset != kRingHeaderBytes ||
      contract->consumer_table_slots == 0u ||
      contract->consumer_table_slots > kMaxTrackedConsumers ||
      contract->retention_policy >
          static_cast<uint8_t>(RetentionPolicy::kAtLeastOneConsumed) ||
      contract->ring_offset !=
          kRingHeaderBytes +
              contract->consumer_table_slots * sizeof(ConsumerEntry) ||
      contract->payload_size == 0u ||
      contract->slot_payload_off < sizeof(InlineSlotHeader) ||
      contract->slot_stride <
          contract->slot_payload_off + contract->payload_size) {
    return UMX_ERR_CORRUPTED;
  }

  const uint64_t min_bytes =
      static_cast<uint64_t>(contract->ring_offset) +
      static_cast<uint64_t>(contract->physical_slots) * contract->slot_stride;
  if (contract->total_bytes < min_bytes || region.size < contract->total_bytes) {
    return UMX_ERR_CORRUPTED;
  }

  // Verify type contract.
  if (contract->payload_size != expected_cfg.payload_size ||
      contract->payload_align != expected_cfg.payload_align ||
      (expected_cfg.type_hash != 0u &&
       contract->type_hash != expected_cfg.type_hash)) {
    return UMX_ERR_TYPE_MISMATCH;
  }

  // Verify QoS compatibility (queue_depth == 0 in expected_cfg means "accept creator's QoS").
  if (expected_cfg.queue_depth != 0u) {
    const uint32_t exp_qd = RoundUpPow2(expected_cfg.queue_depth);
    if (contract->queue_depth != exp_qd ||
        contract->overflow_policy != static_cast<uint8_t>(expected_cfg.overflow) ||
        contract->durability != static_cast<uint8_t>(expected_cfg.durability) ||
        contract->retention_policy !=
            static_cast<uint8_t>(expected_cfg.retention)) {
      return UMX_ERR_QOS_MISMATCH;
    }
  }

  base_ = region.data;
  size_ = region.size;
  contract_ = contract;
  hot_ = hot;
  return UMX_OK;
}

void InlineRing::AdvanceConsumedSeq() noexcept {
  if (!valid()) return;
  const uint32_t cur =
      hot_->consumed_seq.load(std::memory_order_acquire) & detail::kSeqMask;
  const uint32_t cur_write =
      hot_->write_seq.load(std::memory_order_acquire) & detail::kSeqMask;
  const uint32_t span = detail::SeqDiff(cur_write, cur);
  if (span == 0u || span >= detail::kSeqHalf) {
    return;
  }
  const uint32_t limit =
      span > contract_->physical_slots ? contract_->physical_slots : span;
  uint32_t adv = 0u;
  for (uint32_t i = 0u; i < limit; ++i) {
    const uint32_t s = (cur + i) & detail::kSeqMask;
    const uint32_t phys = s & (contract_->physical_slots - 1u);
    const auto *hdr = reinterpret_cast<const InlineSlotHeader *>(SlotPtr(phys));
    const uint32_t cm = hdr->consumed_mark.load(std::memory_order_acquire);
    if (cm == MakeConsumedMark(s) ||
        hdr->slot_tag.load(std::memory_order_acquire) ==
            detail::MakeSlotTag(s, detail::kSlotDiscarded)) {
      ++adv;
    } else {
      break;
    }
  }
  if (adv > 0u) {
    detail::AdvanceSeqMonotonicAtomic(&hot_->consumed_seq,
                                      (cur + adv) & detail::kSeqMask);
  }
}

uint32_t InlineRing::ReclaimStaleConsumers() noexcept {
  if (!valid() ||
      contract_->scope == static_cast<uint8_t>(Scope::kProcess)) {
    return 0u;
  }
  return detail::ConsumerTableReclaimStale(
      hot_, ConsumerTable(), contract_->consumer_table_slots,
      /*dec_active_subs=*/true);
}

uint32_t InlineRing::ReclaimOwner(uint32_t dead_owner_id) noexcept {
  if (!valid()) return 0u;
  return detail::ConsumerTableReclaimOwner(
      hot_, ConsumerTable(), contract_->consumer_table_slots, dead_owner_id,
      /*dec_active_subs=*/true);
}

// ============================================================================
// InlineLoan
// ============================================================================

InlineLoan::InlineLoan(InlineLoan &&other) noexcept
    : ring_(other.ring_),
      slot_ptr_(other.slot_ptr_),
      payload_(other.payload_),
      payload_size_(other.payload_size_),
      seq_(other.seq_),
      source_id_(other.source_id_) {
  other.ring_ = nullptr;
  other.slot_ptr_ = nullptr;
  other.payload_ = nullptr;
  other.payload_size_ = 0u;
}

InlineLoan &InlineLoan::operator=(InlineLoan &&other) noexcept {
  if (this != &other) {
    Discard();
    ring_ = other.ring_;
    slot_ptr_ = other.slot_ptr_;
    payload_ = other.payload_;
    payload_size_ = other.payload_size_;
    seq_ = other.seq_;
    source_id_ = other.source_id_;
    other.ring_ = nullptr;
    other.slot_ptr_ = nullptr;
    other.payload_ = nullptr;
    other.payload_size_ = 0u;
  }
  return *this;
}

umx_err InlineLoan::Send(uint64_t stamp_ns, uint16_t flags) noexcept {
  if (!valid()) {
    return UMX_ERR_INVALID;
  }
  auto *hdr = reinterpret_cast<InlineSlotHeader *>(slot_ptr_);
  const uint64_t now_ns = pal::MonotonicTimeNs();
  const uint64_t eff_stamp = (stamp_ns != 0u) ? stamp_ns : now_ns;
  const uint32_t epoch = ring_->hot()->epoch.load(std::memory_order_relaxed);

  StoreSlotEnvelope(hdr, epoch, now_ns, eff_stamp, source_id_, flags);
  hdr->slot_tag.store(detail::MakeSlotTag(seq_, detail::kSlotCommitted),
                      std::memory_order_release);
  PublishLatestSeq(ring_->hot(), seq_);
  NotifyChannel(ring_->hot(), ring_->contract()->scope != UMX_SCOPE_PROCESS);

  ring_ = nullptr;
  slot_ptr_ = nullptr;
  payload_ = nullptr;
  payload_size_ = 0u;
  return UMX_OK;
}

void InlineLoan::Discard() noexcept {
  if (!valid()) {
    return;
  }
  auto *hdr = reinterpret_cast<InlineSlotHeader *>(slot_ptr_);
  hdr->slot_tag.store(detail::MakeSlotTag(seq_, detail::kSlotDiscarded),
                      std::memory_order_release);
  if (ring_->contract()->retention_policy ==
      static_cast<uint8_t>(RetentionPolicy::kAtLeastOneConsumed)) {
    ring_->AdvanceConsumedSeq();
  }
  ring_ = nullptr;
  slot_ptr_ = nullptr;
  payload_ = nullptr;
  payload_size_ = 0u;
}

// ============================================================================
// InlineWriter
// ============================================================================

InlineWriter::InlineWriter(InlineWriter &&other) noexcept
    : ring_(other.ring_),
      source_id_(other.source_id_),
      writer_pid_(other.writer_pid_),
      cached_min_seq_(other.cached_min_seq_),
      cached_strict_mask_(other.cached_strict_mask_),
      registered_(other.registered_) {
  other.ring_ = InlineRing{};
  other.registered_ = false;
}

InlineWriter &InlineWriter::operator=(InlineWriter &&other) noexcept {
  if (this != &other) {
    Close();
    ring_ = other.ring_;
    source_id_ = other.source_id_;
    writer_pid_ = other.writer_pid_;
    cached_min_seq_ = other.cached_min_seq_;
    cached_strict_mask_ = other.cached_strict_mask_;
    registered_ = other.registered_;
    other.ring_ = InlineRing{};
    other.registered_ = false;
  }
  return *this;
}

umx_err InlineWriter::Bind(const InlineRing &ring, uint32_t source_id) noexcept {
  if (!ring.valid()) {
    return UMX_ERR_INVALID;
  }
  Close();
  ring_ = ring;
  source_id_ = source_id;
  writer_pid_ = detail::CurrentOsPid();
  const uint32_t cur_write =
      ring_.hot()->write_seq.load(std::memory_order_acquire) & detail::kSeqMask;
  (void)detail::ComputeBackpressureFloor(
      ring_.contract(), ring_.hot(), ring_.ConsumerTable(),
      ring_.contract()->consumer_table_slots, cur_write, &cached_min_seq_,
      &cached_strict_mask_);
  ring_.hot()->active_pubs.fetch_add(1u, std::memory_order_acq_rel);
  registered_ = true;
  return UMX_OK;
}

void InlineWriter::Close() noexcept {
  if (registered_ && ring_.valid()) {
    ring_.hot()->active_pubs.fetch_sub(1u, std::memory_order_acq_rel);
  }
  registered_ = false;
  ring_ = InlineRing{};
}

umx_err InlineWriter::ClaimNextSeq(uint32_t *out_seq) noexcept {
  const auto *contract = ring_.contract();
  auto *hot = ring_.hot();

  const bool is_reject_new =
      contract->overflow_policy ==
      static_cast<uint8_t>(OverflowPolicy::kRejectNew);
  const bool is_at_least_one =
      contract->retention_policy ==
      static_cast<uint8_t>(RetentionPolicy::kAtLeastOneConsumed);

  // Zero-overhead wait-free fast path when no backpressure policy or strict
  // consumer is active on this topic.
  if (!is_reject_new && !is_at_least_one &&
      hot->strict_mask.load(std::memory_order_acquire) == 0u) {
    *out_seq =
        hot->write_seq.fetch_add(1u, std::memory_order_acq_rel) & detail::kSeqMask;
    return UMX_OK;
  }

  bool reclaimed_stale = false;
  uint32_t spin_iter = 0u;
  uint32_t cur_raw = hot->write_seq.load(std::memory_order_acquire);
  for (;;) {
    const uint32_t cur_seq = cur_raw & detail::kSeqMask;
    const uint32_t live_mask = hot->strict_mask.load(std::memory_order_acquire);
    const bool need_refresh =
        (live_mask != cached_strict_mask_) ||
        (detail::SeqDiff(cur_seq, cached_min_seq_) >= contract->queue_depth);

    if (need_refresh) {
      if (is_at_least_one) {
        ring_.AdvanceConsumedSeq();
      }
      uint32_t min_seq = cur_seq;
      const bool has_floor = detail::ComputeBackpressureFloor(
          contract, hot, ring_.ConsumerTable(), contract->consumer_table_slots,
          cur_seq, &min_seq, &cached_strict_mask_);
      cached_min_seq_ = min_seq;

      if (has_floor &&
          detail::SeqDiff(cur_seq, cached_min_seq_) >= contract->queue_depth) {
        if (!reclaimed_stale && ring_.ReclaimStaleConsumers() > 0u) {
          reclaimed_stale = true;
          cur_raw = hot->write_seq.load(std::memory_order_acquire);
          continue;
        }
        return UMX_ERR_FULL;
      }
    }

    const uint32_t phys = cur_seq & (contract->physical_slots - 1u);
    const auto *slot_hdr =
        reinterpret_cast<const InlineSlotHeader *>(ring_.SlotPtr(phys));
    const uint32_t cur_tag = slot_hdr->slot_tag.load(std::memory_order_acquire);
    if (detail::SlotTagState(cur_tag) == detail::kSlotWriting) {
      const uint32_t wpid = slot_hdr->writer_pid.load(std::memory_order_acquire);
      if (wpid == 0u || wpid == writer_pid_ || !detail::IsOsProcessDead(wpid)) {
        return UMX_ERR_BUSY;
      }
    }

    if (hot->write_seq.compare_exchange_weak(cur_raw, cur_raw + 1u,
                                             std::memory_order_acq_rel,
                                             std::memory_order_acquire)) {
      *out_seq = cur_seq;
      return UMX_OK;
    }
    pal::SpinBackoffStep(spin_iter++);
  }
}

umx_err InlineWriter::Publish(const void *data, uint64_t stamp_ns,
                              uint16_t flags) noexcept {
  if (!valid() || !data) {
    return UMX_ERR_INVALID;
  }

  uint32_t seq = 0u;
  const umx_err err = ClaimNextSeq(&seq);
  if (err != UMX_OK) {
    return err;
  }

  const auto *contract = ring_.contract();
  auto *hot = ring_.hot();
  const uint32_t phys = seq & (contract->physical_slots - 1u);
  uint8_t *slot = ring_.SlotPtr(phys);
  auto *hdr = reinterpret_cast<InlineSlotHeader *>(slot);

  // Acq-rel RMW guarantees `kSlotWriting` is visible before any subsequent
  // envelope/payload stores on out-of-order CPUs (e.g. ARM64).
  hdr->slot_tag.exchange(detail::MakeSlotTag(seq, detail::kSlotWriting),
                         std::memory_order_acq_rel);
  hdr->writer_pid.store(writer_pid_, std::memory_order_release);

  const uint64_t now_ns = pal::MonotonicTimeNs();
  const uint64_t eff_stamp = (stamp_ns != 0u) ? stamp_ns : now_ns;
  const uint32_t epoch = hot->epoch.load(std::memory_order_relaxed);

  StoreSlotEnvelope(hdr, epoch, now_ns, eff_stamp, source_id_, flags);
  WritePayloadAtomic(slot + contract->slot_payload_off, data,
                     contract->payload_size);

  hdr->slot_tag.store(detail::MakeSlotTag(seq, detail::kSlotCommitted),
                      std::memory_order_release);
  PublishLatestSeq(hot, seq);
  NotifyChannel(hot, contract->scope != UMX_SCOPE_PROCESS);
  return UMX_OK;
}

umx_err InlineWriter::Loan(InlineLoan *out_loan) noexcept {
  if (!valid() || !out_loan) {
    return UMX_ERR_INVALID;
  }
  out_loan->Discard();

  uint32_t seq = 0u;
  const umx_err err = ClaimNextSeq(&seq);
  if (err != UMX_OK) {
    return err;
  }

  const auto *contract = ring_.contract();
  auto *hot = ring_.hot();
  const uint32_t phys = seq & (contract->physical_slots - 1u);
  uint8_t *slot = ring_.SlotPtr(phys);
  auto *hdr = reinterpret_cast<InlineSlotHeader *>(slot);

  hdr->slot_tag.exchange(detail::MakeSlotTag(seq, detail::kSlotWriting),
                         std::memory_order_acq_rel);
  hdr->writer_pid.store(writer_pid_, std::memory_order_release);

  const uint64_t now_ns = pal::MonotonicTimeNs();
  StoreSlotEnvelope(hdr, hot->epoch.load(std::memory_order_relaxed), now_ns,
                    now_ns, source_id_, 0u);
  ZeroPayloadAtomic(slot + contract->slot_payload_off, contract->payload_size);

  out_loan->ring_ = &ring_;
  out_loan->slot_ptr_ = slot;
  out_loan->payload_ = slot + contract->slot_payload_off;
  out_loan->payload_size_ = contract->payload_size;
  out_loan->seq_ = seq;
  out_loan->source_id_ = source_id_;
  return UMX_OK;
}

// ============================================================================
// InlineReader
// ============================================================================

InlineReader::InlineReader(InlineReader &&other) noexcept
    : ring_(other.ring_),
      policy_(other.policy_),
      delivery_(other.delivery_),
      start_pos_(other.start_pos_),
      group_id_(other.group_id_),
      is_strict_(other.is_strict_),
      epoch_(other.epoch_),
      next_seq_(other.next_seq_),
      dropped_count_(other.dropped_count_),
      reader_pid_(other.reader_pid_),
      consumer_slot_(other.consumer_slot_),
      registered_(other.registered_),
      has_stall_timer_(other.has_stall_timer_),
      stalled_seq_(other.stalled_seq_),
      stall_since_ns_(other.stall_since_ns_) {
  other.ring_ = InlineRing{};
  other.consumer_slot_ = -1;
  other.registered_ = false;
  other.has_stall_timer_ = false;
}

InlineReader &InlineReader::operator=(InlineReader &&other) noexcept {
  if (this != &other) {
    Close();
    ring_ = other.ring_;
    policy_ = other.policy_;
    delivery_ = other.delivery_;
    start_pos_ = other.start_pos_;
    group_id_ = other.group_id_;
    is_strict_ = other.is_strict_;
    epoch_ = other.epoch_;
    next_seq_ = other.next_seq_;
    dropped_count_ = other.dropped_count_;
    reader_pid_ = other.reader_pid_;
    consumer_slot_ = other.consumer_slot_;
    registered_ = other.registered_;
    has_stall_timer_ = other.has_stall_timer_;
    stalled_seq_ = other.stalled_seq_;
    stall_since_ns_ = other.stall_since_ns_;
    other.ring_ = InlineRing{};
    other.consumer_slot_ = -1;
    other.registered_ = false;
    other.has_stall_timer_ = false;
  }
  return *this;
}

uint32_t InlineReader::ComputeInitialCursor() const noexcept {
  const auto *hot = ring_.hot();
  const auto *contract = ring_.contract();

  const uint32_t raw_write = hot->write_seq.load(std::memory_order_acquire);
  const uint32_t cur_write = raw_write & detail::kSeqMask;
  const uint32_t pub_cnt = hot->published_count.load(std::memory_order_acquire);

  if (start_pos_ == StartPosition::kFromCurrent) {
    return cur_write;
  }
  if (start_pos_ == StartPosition::kFromLatest) {
    return (pub_cnt > 0u)
               ? (hot->latest_seq.load(std::memory_order_acquire) &
                  detail::kSeqMask)
               : cur_write;
  }
  if (start_pos_ == StartPosition::kFromEarliest) {
    if (pub_cnt == 0u) return cur_write;
    if (raw_write <= contract->queue_depth) {
      return 0u;
    }
    return (cur_write - contract->queue_depth) & detail::kSeqMask;
  }

  // StartPosition::kAuto
  if (contract->retention_policy ==
          static_cast<uint8_t>(RetentionPolicy::kAtLeastOneConsumed) &&
      pub_cnt > 0u) {
    const uint32_t cseq =
        hot->consumed_seq.load(std::memory_order_acquire) & detail::kSeqMask;
    const uint32_t unconsumed = detail::SeqDiff(cur_write, cseq);
    if (unconsumed > 0u && unconsumed <= contract->queue_depth) {
      return cseq;
    }
  }

  if (contract->durability ==
          static_cast<uint8_t>(Durability::kTransientLocal) &&
      pub_cnt > 0u) {
    if (contract->overflow_policy ==
        static_cast<uint8_t>(OverflowPolicy::kRejectNew)) {
      const uint32_t floor =
          hot->floor_seq.load(std::memory_order_acquire) & detail::kSeqMask;
      if (detail::SeqDiff(cur_write, floor) > 0u &&
          detail::SeqDiff(cur_write, floor) <= contract->queue_depth) {
        return floor;
      }
      return hot->latest_seq.load(std::memory_order_acquire) & detail::kSeqMask;
    }
    return hot->latest_seq.load(std::memory_order_acquire) & detail::kSeqMask;
  }
  return cur_write;
}

void InlineReader::SyncCursorForCurrentEpoch() noexcept {
  auto *hot = ring_.hot();
  epoch_ = hot->epoch.load(std::memory_order_acquire);
  has_stall_timer_ = false;
  next_seq_ = ComputeInitialCursor();
}

void InlineReader::PublishReaderCursor() noexcept {
  auto *hot = ring_.hot();
  if (group_id_ == 0u && consumer_slot_ >= 0) {
    ConsumerEntry *e = ring_.ConsumerTable() + consumer_slot_;
    e->claim_seq.store(next_seq_, std::memory_order_release);
    e->safe_seq.store(next_seq_, std::memory_order_release);
  }
  if (is_strict_) {
    detail::AdvanceSeqMonotonicAtomic(&hot->floor_seq, next_seq_);
  }
}

umx_err InlineReader::Bind(const InlineRing &ring,
                           const SubscribeOptions &opts) noexcept {
  if (!ring.valid()) {
    return UMX_ERR_INVALID;
  }
  const bool eff_strict =
      detail::ResolveEffectiveStrict(ring.contract(), opts.delivery);
  if (eff_strict && opts.consume == ConsumePolicy::kLatest) {
    // Strict delivery cannot silently skip samples via kLatest.
    return UMX_ERR_INVALID;
  }

  Close();
  ring_ = ring;
  policy_ = opts.consume;
  delivery_ = opts.delivery;
  start_pos_ = opts.start_pos;
  group_id_ = opts.group_id;
  is_strict_ = eff_strict;
  dropped_count_ = 0u;
  reader_pid_ = (opts.owner_id != 0u) ? opts.owner_id : detail::CurrentOsPid();

  SyncCursorForCurrentEpoch();

  auto *hot = ring_.hot();
  const auto *contract = ring_.contract();
  if (is_strict_ || group_id_ != 0u) {
    const bool anchor_current =
        (start_pos_ == StartPosition::kFromCurrent) ||
        (start_pos_ == StartPosition::kAuto &&
         contract->durability == static_cast<uint8_t>(Durability::kVolatile) &&
         contract->retention_policy !=
             static_cast<uint8_t>(RetentionPolicy::kAtLeastOneConsumed));
    bool created_new = false;
    const umx_err rc = detail::ConsumerTableBind(
        hot, ring_.ConsumerTable(), contract->consumer_table_slots, group_id_,
        is_strict_, next_seq_, anchor_current, epoch_, reader_pid_,
        /*dec_stale_active_subs=*/true, &consumer_slot_, &created_new);
    if (rc != UMX_OK) {
      ring_ = InlineRing{};
      consumer_slot_ = -1;
      return rc;
    }
    const ConsumerEntry *e = ring_.ConsumerTable() + consumer_slot_;
    next_seq_ = e->claim_seq.load(std::memory_order_acquire) & detail::kSeqMask;
  }

  hot->active_subs.fetch_add(1u, std::memory_order_acq_rel);
  registered_ = true;
  return UMX_OK;
}

void InlineReader::Close() noexcept {
  if (registered_ && ring_.valid()) {
    auto *hot = ring_.hot();
    if (consumer_slot_ >= 0) {
      detail::ConsumerTableUnbind(hot, ring_.ConsumerTable(),
                                  ring_.contract()->consumer_table_slots,
                                  consumer_slot_, reader_pid_);
      consumer_slot_ = -1;
    }
    hot->active_subs.fetch_sub(1u, std::memory_order_acq_rel);
  }
  registered_ = false;
  has_stall_timer_ = false;
  is_strict_ = false;
  group_id_ = 0u;
  ring_ = InlineRing{};
}

bool InlineReader::HasData() const noexcept {
  if (!valid()) return false;
  const auto *contract = ring_.contract();
  const auto *hot = ring_.hot();
  if (hot->epoch.load(std::memory_order_acquire) != epoch_) {
    return hot->published_count.load(std::memory_order_acquire) > 0u &&
           (start_pos_ == StartPosition::kFromLatest ||
            start_pos_ == StartPosition::kFromEarliest ||
            contract->durability ==
                static_cast<uint8_t>(Durability::kTransientLocal));
  }
  if (hot->published_count.load(std::memory_order_acquire) == 0u) {
    return false;
  }

  const uint32_t cursor_seq =
      (group_id_ != 0u && consumer_slot_ >= 0)
          ? (ring_.ConsumerTable()[consumer_slot_].claim_seq.load(
                 std::memory_order_acquire) &
             detail::kSeqMask)
          : next_seq_;

  if (policy_ == ConsumePolicy::kLatest) {
    const uint32_t latest =
        hot->latest_seq.load(std::memory_order_acquire) & detail::kSeqMask;
    const uint32_t after_latest = (latest + 1u) & detail::kSeqMask;
    return detail::SeqAfter(after_latest, cursor_seq);
  }

  const uint32_t cur_write =
      hot->write_seq.load(std::memory_order_acquire) & detail::kSeqMask;
  const uint32_t avail = detail::SeqDiff(cur_write, cursor_seq);
  if (avail == 0u || avail >= detail::kSeqHalf) {
    return false;
  }

  uint32_t start_seq = cursor_seq;
  uint32_t count = avail;
  if (!is_strict_ && avail > contract->queue_depth) {
    start_seq = (cur_write - contract->queue_depth) & detail::kSeqMask;
    count = contract->queue_depth;
  }
  const uint32_t scan_limit = count > 256u ? 256u : count;
  for (uint32_t i = 0; i < scan_limit; ++i) {
    const uint32_t s = (start_seq + i) & detail::kSeqMask;
    const uint32_t phys = s & (contract->physical_slots - 1u);
    const auto *hdr = reinterpret_cast<const InlineSlotHeader *>(ring_.SlotPtr(phys));
    const uint32_t tag = hdr->slot_tag.load(std::memory_order_acquire);
    if (tag == detail::MakeSlotTag(s, detail::kSlotCommitted)) {
      return true;
    }
    if (tag != detail::MakeSlotTag(s, detail::kSlotDiscarded)) {
      break;
    }
  }
  return false;
}

umx_err InlineReader::TryTakeGrouped(void *dst, SampleMeta *meta_out) noexcept {
  const auto *contract = ring_.contract();
  auto *hot = ring_.hot();
  ConsumerEntry *entry = ring_.ConsumerTable() + consumer_slot_;

  const uint32_t live_epoch = hot->epoch.load(std::memory_order_acquire);
  if (UMX_UNLIKELY(live_epoch != epoch_)) {
    epoch_ = live_epoch;
    has_stall_timer_ = false;
    const uint32_t reset_seq = ComputeInitialCursor();
    detail::ConsumerSyncGroupEpoch(hot, entry, live_epoch, reset_seq,
                                   reader_pid_);
  }

  if (hot->published_count.load(std::memory_order_acquire) == 0u) {
    return UMX_ERR_EMPTY;
  }

  umx_err result = UMX_ERR_EMPTY;
  uint32_t claimed_seq = 0u;
  {
    detail::ConsumerInflightGuard inflight_guard(entry);

    if (policy_ == ConsumePolicy::kLatest) {
      for (uint32_t retry = 0u; retry < 8u; ++retry) {
        const uint32_t latest =
            hot->latest_seq.load(std::memory_order_acquire) & detail::kSeqMask;
        const uint32_t after_latest = (latest + 1u) & detail::kSeqMask;
        uint32_t cur_claim =
            entry->claim_seq.load(std::memory_order_acquire) & detail::kSeqMask;
        if (!detail::SeqAfter(after_latest, cur_claim)) {
          return UMX_ERR_EMPTY;
        }
        const uint32_t phys = latest & (contract->physical_slots - 1u);
        uint8_t *slot = ring_.SlotPtr(phys);
        auto *hdr = reinterpret_cast<InlineSlotHeader *>(slot);
        const uint32_t expected_tag =
            detail::MakeSlotTag(latest, detail::kSlotCommitted);
        if (hdr->slot_tag.load(std::memory_order_acquire) != expected_tag) {
          pal::SpinBackoffStep(retry);
          continue;
        }
        if (!entry->claim_seq.compare_exchange_weak(
                cur_claim, after_latest, std::memory_order_acq_rel,
                std::memory_order_acquire)) {
          continue;
        }
        ReadPayloadAtomic(dst, slot + contract->slot_payload_off,
                          contract->payload_size);
        LoadSlotEnvelope(hdr, latest, contract->payload_size, meta_out);
        if (!VerifySlotTagAfterRead(hdr, expected_tag)) {
          pal::SpinBackoffStep(retry);
          continue;
        }
        const uint32_t skipped = detail::SeqDiff(latest, cur_claim);
        if (skipped > 0u && skipped < detail::kSeqHalf) {
          dropped_count_ += skipped;
        }
        hdr->consumed_mark.store(MakeConsumedMark(latest),
                                 std::memory_order_release);
        claimed_seq = latest;
        next_seq_ = after_latest;
        result = UMX_OK;
        break;
      }
    } else {
      const uint32_t max_window =
          is_strict_ ? contract->physical_slots : contract->queue_depth;
      for (;;) {
        const uint32_t cur_write =
            hot->write_seq.load(std::memory_order_acquire) & detail::kSeqMask;
        uint32_t desired =
            entry->claim_seq.load(std::memory_order_acquire) & detail::kSeqMask;
        const uint32_t avail = detail::SeqDiff(cur_write, desired);
        if (avail == 0u || avail >= detail::kSeqHalf) {
          result = UMX_ERR_EMPTY;
          break;
        }

        if (!is_strict_ && avail > max_window) {
          const uint32_t oldest = (cur_write - max_window) & detail::kSeqMask;
          if (entry->claim_seq.compare_exchange_weak(
                  desired, oldest, std::memory_order_acq_rel,
                  std::memory_order_acquire)) {
            dropped_count_ += detail::SeqDiff(oldest, desired);
          }
          has_stall_timer_ = false;
          continue;
        }

        const uint32_t phys = desired & (contract->physical_slots - 1u);
        uint8_t *slot = ring_.SlotPtr(phys);
        auto *hdr = reinterpret_cast<InlineSlotHeader *>(slot);
        const uint32_t expected_committed =
            detail::MakeSlotTag(desired, detail::kSlotCommitted);
        const uint32_t expected_discarded =
            detail::MakeSlotTag(desired, detail::kSlotDiscarded);

        uint32_t tag1 = hdr->slot_tag.load(std::memory_order_acquire);
        if (tag1 == expected_discarded) {
          (void)entry->claim_seq.compare_exchange_weak(
              desired, (desired + 1u) & detail::kSeqMask,
              std::memory_order_acq_rel, std::memory_order_acquire);
          has_stall_timer_ = false;
          continue;
        }

        if (tag1 != expected_committed) {
          const uint32_t fresh_write =
              hot->write_seq.load(std::memory_order_acquire) & detail::kSeqMask;
          if (detail::SeqDiff(fresh_write, desired) <= 1u) {
            result = UMX_ERR_EMPTY;
            break;
          }

          bool became_ready = false;
          for (uint32_t spin = 0u; spin < 16u; ++spin) {
            pal::SpinBackoffStep(spin);
            tag1 = hdr->slot_tag.load(std::memory_order_acquire);
            if (tag1 == expected_committed || tag1 == expected_discarded) {
              became_ready = true;
              break;
            }
          }
          if (!became_ready) {
            if (tag1 == detail::MakeSlotTag(desired, detail::kSlotWriting)) {
              const uint32_t wpid =
                  hdr->writer_pid.load(std::memory_order_acquire);
              if (wpid == 0u || wpid == reader_pid_ ||
                  !detail::IsOsProcessDead(wpid)) {
                result = UMX_ERR_EMPTY;
                break;
              }
            } else {
#if UMX_ENABLE_SHM
              const uint64_t now_ns = pal::MonotonicTimeNs();
              if (!has_stall_timer_ || stalled_seq_ != desired) {
                has_stall_timer_ = true;
                stalled_seq_ = desired;
                stall_since_ns_ = now_ns;
                result = UMX_ERR_EMPTY;
                break;
              }
              if (now_ns < stall_since_ns_ ||
                  (now_ns - stall_since_ns_) < kOrphanPreWriteTimeoutNs) {
                result = UMX_ERR_EMPTY;
                break;
              }
#else
              result = UMX_ERR_EMPTY;
              break;
#endif
            }
            if (entry->claim_seq.compare_exchange_weak(
                    desired, (desired + 1u) & detail::kSeqMask,
                    std::memory_order_acq_rel, std::memory_order_acquire)) {
              ++dropped_count_;
            }
            has_stall_timer_ = false;
            continue;
          }
          if (tag1 == expected_discarded) {
            (void)entry->claim_seq.compare_exchange_weak(
                desired, (desired + 1u) & detail::kSeqMask,
                std::memory_order_acq_rel, std::memory_order_acquire);
            has_stall_timer_ = false;
            continue;
          }
        }

        // Slot `desired` is committed — compete atomically to claim it for this worker.
        const uint32_t next_s = (desired + 1u) & detail::kSeqMask;
        if (!entry->claim_seq.compare_exchange_weak(
                desired, next_s, std::memory_order_acq_rel,
                std::memory_order_acquire)) {
          continue;
        }

        ReadPayloadAtomic(dst, slot + contract->slot_payload_off,
                          contract->payload_size);
        LoadSlotEnvelope(hdr, desired, contract->payload_size, meta_out);
        if (!VerifySlotTagAfterRead(hdr, expected_committed)) {
          // Overwritten concurrently under kBestEffort; record drop and retry.
          ++dropped_count_;
          continue;
        }

        hdr->consumed_mark.store(MakeConsumedMark(desired),
                                 std::memory_order_release);
        claimed_seq = desired;
        next_seq_ = next_s;
        has_stall_timer_ = false;
        result = UMX_OK;
        break;
      }
    }
  }  // ConsumerInflightGuard exits and updates entry->safe_seq here!

  if (result == UMX_OK) {
    (void)claimed_seq;
    if (is_strict_) {
      detail::AdvanceSeqMonotonicAtomic(
          &hot->floor_seq, entry->safe_seq.load(std::memory_order_acquire));
    }
    if (contract->retention_policy ==
        static_cast<uint8_t>(RetentionPolicy::kAtLeastOneConsumed)) {
      ring_.AdvanceConsumedSeq();
    }
  }
  return result;
}

umx_err InlineReader::TryTake(void *dst, SampleMeta *meta_out) noexcept {
  if (!valid() || !dst) {
    return UMX_ERR_INVALID;
  }

  if (group_id_ != 0u && consumer_slot_ >= 0) {
    return TryTakeGrouped(dst, meta_out);
  }

  const auto *contract = ring_.contract();
  auto *hot = ring_.hot();

  // Seamless reconnect if an abandoned SHM segment was taken over under a new epoch.
  if (UMX_UNLIKELY(hot->epoch.load(std::memory_order_acquire) != epoch_)) {
    SyncCursorForCurrentEpoch();
    if (consumer_slot_ >= 0) {
      ConsumerEntry *e = ring_.ConsumerTable() + consumer_slot_;
      e->claim_seq.store(next_seq_, std::memory_order_release);
      e->safe_seq.store(next_seq_, std::memory_order_release);
      e->epoch.store(epoch_, std::memory_order_release);
    }
  }

  if (hot->published_count.load(std::memory_order_acquire) == 0u) {
    return UMX_ERR_EMPTY;
  }

  if (policy_ == ConsumePolicy::kLatest) {
    for (uint32_t retry = 0u; retry < 8u; ++retry) {
      const uint32_t latest =
          hot->latest_seq.load(std::memory_order_acquire) & detail::kSeqMask;
      const uint32_t after_latest = (latest + 1u) & detail::kSeqMask;
      if (!detail::SeqAfter(after_latest, next_seq_)) {
        return UMX_ERR_EMPTY;
      }

      const uint32_t phys = latest & (contract->physical_slots - 1u);
      uint8_t *slot = ring_.SlotPtr(phys);
      auto *hdr = reinterpret_cast<InlineSlotHeader *>(slot);
      const uint32_t expected_tag =
          detail::MakeSlotTag(latest, detail::kSlotCommitted);

      const uint32_t tag1 = hdr->slot_tag.load(std::memory_order_acquire);
      if (tag1 != expected_tag) {
        pal::SpinBackoffStep(retry);
        continue;
      }

      ReadPayloadAtomic(dst, slot + contract->slot_payload_off,
                        contract->payload_size);
      LoadSlotEnvelope(hdr, latest, contract->payload_size, meta_out);

      if (!VerifySlotTagAfterRead(hdr, expected_tag)) {
        pal::SpinBackoffStep(retry);
        continue;
      }

      const uint32_t skipped = detail::SeqDiff(latest, next_seq_);
      if (skipped > 0u && skipped < detail::kSeqHalf) {
        dropped_count_ += skipped;
      }
      hdr->consumed_mark.store(MakeConsumedMark(latest),
                               std::memory_order_release);
      next_seq_ = after_latest;
      PublishReaderCursor();
      if (contract->retention_policy ==
          static_cast<uint8_t>(RetentionPolicy::kAtLeastOneConsumed)) {
        ring_.AdvanceConsumedSeq();
      }
      return UMX_OK;
    }
    return UMX_ERR_EMPTY;
  }

  // ConsumePolicy::kSequential
  for (;;) {
    const uint32_t cur_write =
        hot->write_seq.load(std::memory_order_acquire) & detail::kSeqMask;
    const uint32_t avail = detail::SeqDiff(cur_write, next_seq_);
    if (avail == 0u || avail >= detail::kSeqHalf) {
      return UMX_ERR_EMPTY;
    }

    // Ring overrun check: jump to oldest retained logical slot and count drops.
    const uint32_t max_window =
        is_strict_ ? contract->physical_slots : contract->queue_depth;
    if (avail > max_window) {
      const uint32_t oldest = (cur_write - max_window) & detail::kSeqMask;
      const uint32_t overrun = detail::SeqDiff(oldest, next_seq_);
      dropped_count_ += overrun;
      next_seq_ = oldest;
      has_stall_timer_ = false;
    }

    const uint32_t desired = next_seq_;
    const uint32_t phys = desired & (contract->physical_slots - 1u);
    uint8_t *slot = ring_.SlotPtr(phys);
    auto *hdr = reinterpret_cast<InlineSlotHeader *>(slot);
    const uint32_t expected_committed =
        detail::MakeSlotTag(desired, detail::kSlotCommitted);
    const uint32_t expected_discarded =
        detail::MakeSlotTag(desired, detail::kSlotDiscarded);

    uint32_t tag1 = hdr->slot_tag.load(std::memory_order_acquire);
    if (tag1 == expected_discarded) {
      next_seq_ = (desired + 1u) & detail::kSeqMask;
      has_stall_timer_ = false;
      PublishReaderCursor();
      continue;
    }

    if (tag1 != expected_committed) {
      const uint32_t fresh_write =
          hot->write_seq.load(std::memory_order_acquire) & detail::kSeqMask;
      if (detail::SeqDiff(fresh_write, desired) <= 1u) {
        return UMX_ERR_EMPTY;
      }

      bool became_ready = false;
      for (uint32_t spin = 0u; spin < 16u; ++spin) {
        pal::SpinBackoffStep(spin);
        tag1 = hdr->slot_tag.load(std::memory_order_acquire);
        if (tag1 == expected_committed || tag1 == expected_discarded) {
          became_ready = true;
          break;
        }
      }
      if (!became_ready) {
        if (tag1 == detail::MakeSlotTag(desired, detail::kSlotWriting)) {
          const uint32_t wpid = hdr->writer_pid.load(std::memory_order_acquire);
          if (wpid == 0u || wpid == reader_pid_ ||
              !detail::IsOsProcessDead(wpid)) {
            return UMX_ERR_EMPTY;
          }
        } else {
#if UMX_ENABLE_SHM
          const uint64_t now_ns = pal::MonotonicTimeNs();
          if (!has_stall_timer_ || stalled_seq_ != desired) {
            has_stall_timer_ = true;
            stalled_seq_ = desired;
            stall_since_ns_ = now_ns;
            return UMX_ERR_EMPTY;
          }
          if (now_ns < stall_since_ns_ ||
              (now_ns - stall_since_ns_) < kOrphanPreWriteTimeoutNs) {
            return UMX_ERR_EMPTY;
          }
#else
          return UMX_ERR_EMPTY;
#endif
        }

        // Cross-process writer confirmed dead via SIGKILL: skip orphaned slot.
        ++dropped_count_;
        next_seq_ = (desired + 1u) & detail::kSeqMask;
        has_stall_timer_ = false;
        PublishReaderCursor();
        continue;
      }
      if (tag1 == expected_discarded) {
        next_seq_ = (desired + 1u) & detail::kSeqMask;
        has_stall_timer_ = false;
        PublishReaderCursor();
        continue;
      }
    }

    ReadPayloadAtomic(dst, slot + contract->slot_payload_off,
                      contract->payload_size);
    LoadSlotEnvelope(hdr, desired, contract->payload_size, meta_out);

    if (!VerifySlotTagAfterRead(hdr, expected_committed)) {
      continue;
    }

    hdr->consumed_mark.store(MakeConsumedMark(desired),
                             std::memory_order_release);
    next_seq_ = (desired + 1u) & detail::kSeqMask;
    has_stall_timer_ = false;
    PublishReaderCursor();
    if (contract->retention_policy ==
        static_cast<uint8_t>(RetentionPolicy::kAtLeastOneConsumed)) {
      ring_.AdvanceConsumedSeq();
    }
    return UMX_OK;
  }
}

namespace {
bool InlineReaderHasDataThunk(void *ctx) {
  return static_cast<const InlineReader *>(ctx)->HasData();
}
}  // namespace

WaitChannelItem InlineReader::MakeWaitItem() const noexcept {
  WaitChannelItem item{};
  if (valid()) {
    item.hot = ring_.hot();
    item.pred = &InlineReaderHasDataThunk;
    item.ctx = const_cast<InlineReader *>(this);
    item.shared = (ring_.contract()->scope != UMX_SCOPE_PROCESS);
  }
  return item;
}

umx_err InlineReader::WaitForData(
    int64_t timeout_ns, const std::atomic<bool> *cancel) const noexcept {
  if (!valid()) {
    return UMX_ERR_INVALID;
  }
  WakeOptions opts{};
  opts.shared = (ring_.contract()->scope != UMX_SCOPE_PROCESS);
  return WaitChannelBell(ring_.hot(), &InlineReaderHasDataThunk,
                         const_cast<InlineReader *>(this), timeout_ns, opts,
                         cancel);
}

}  // namespace umx
