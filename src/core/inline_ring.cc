#include <umx/inline_ring.h>

#include <string.h>

#if UMX_ENABLE_SHM
#include <errno.h>
#include <signal.h>
#include <unistd.h>
#endif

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
  std::atomic<uint32_t> slot_tag;     // +0:  (seq30 << 2) | state2
  std::atomic<uint32_t> epoch;        // +4:  epoch when written
  std::atomic<uint32_t> pub_ns_lo;    // +8:  published_ns low 32
  std::atomic<uint32_t> pub_ns_hi;    // +12: published_ns high 32
  std::atomic<uint32_t> stamp_ns_lo;  // +16: stamp_ns low 32
  std::atomic<uint32_t> stamp_ns_hi;  // +20: stamp_ns high 32
  std::atomic<uint32_t> source_id;    // +24: publisher source_id
  std::atomic<uint32_t> flags;        // +28: 16-bit sample flags
  std::atomic<uint32_t> writer_pid;   // +32: OS PID for deterministic SIGKILL probe
  std::atomic<uint32_t> reserved_u32; // +36: pad to 40 bytes
};

static_assert(sizeof(InlineSlotHeader) == 40,
              "InlineSlotHeader must be exactly 40 bytes");

uint32_t CurrentProcessId() noexcept {
#if UMX_ENABLE_SHM
  return static_cast<uint32_t>(::getpid());
#else
  return 0u;
#endif
}

bool IsProcessDead(uint32_t pid_u32) noexcept {
#if UMX_ENABLE_SHM
  if (pid_u32 == 0u) {
    return false;
  }
  const pid_t pid = static_cast<pid_t>(pid_u32);
  if (pid <= 0) {
    return false;
  }
  return ::kill(pid, 0) == -1 && errno == ESRCH;
#else
  (void)pid_u32;
  return false;
#endif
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
                     uint32_t *out_phys_slots, uint32_t *out_payload_off,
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

  const uint32_t qdepth = RoundUpPow2(cfg.queue_depth);
  // Allocate 2x physical slots so OverwriteOldest writers never collide with
  // active readers inside [w - qdepth, w - 1] and RejectNew TransientLocal
  // late joiners starting at (w - 1) retain full lossless headroom.
  const uint32_t phys_slots = qdepth * 2u;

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
  if (slots_bytes > SIZE_MAX - kRingHeaderBytes) {
    return false;
  }

  *out_qdepth = qdepth;
  *out_phys_slots = phys_slots;
  *out_payload_off = static_cast<uint32_t>(payload_off);
  *out_stride = static_cast<uint32_t>(stride);
  *out_total = kRingHeaderBytes + slots_bytes;
  return true;
}

/// TSan-clean 32-bit relaxed atomic word copy (Cortex-M3 safe: zero 64-bit atomics).
void WritePayloadAtomic(std::atomic<uint32_t> *dst_words, const void *src,
                        uint32_t len) noexcept {
  const auto *bytes = static_cast<const uint8_t *>(src);
  const uint32_t full_words = len >> 2u;
  for (uint32_t i = 0; i < full_words; ++i) {
    uint32_t w = 0;
    ::memcpy(&w, bytes + (static_cast<size_t>(i) << 2u), sizeof(uint32_t));
    dst_words[i].store(w, std::memory_order_relaxed);
  }
  const uint32_t rem = len & 3u;
  if (rem != 0u) {
    uint32_t tail = 0;
    ::memcpy(&tail, bytes + (static_cast<size_t>(full_words) << 2u), rem);
    dst_words[full_words].store(tail, std::memory_order_relaxed);
  }
}

void ReadPayloadAtomic(void *dst, const std::atomic<uint32_t> *src_words,
                       uint32_t len) noexcept {
  auto *bytes = static_cast<uint8_t *>(dst);
  const uint32_t full_words = len >> 2u;
  for (uint32_t i = 0; i < full_words; ++i) {
    const uint32_t w = src_words[i].load(std::memory_order_relaxed);
    ::memcpy(bytes + (static_cast<size_t>(i) << 2u), &w, sizeof(uint32_t));
  }
  const uint32_t rem = len & 3u;
  if (rem != 0u) {
    const uint32_t tail = src_words[full_words].load(std::memory_order_relaxed);
    ::memcpy(bytes + (static_cast<size_t>(full_words) << 2u), &tail, rem);
  }
}

void ZeroPayloadAtomic(std::atomic<uint32_t> *dst_words, uint32_t len) noexcept {
  const size_t words = AlignUp(len, sizeof(uint32_t)) / sizeof(uint32_t);
  for (size_t i = 0; i < words; ++i) {
    dst_words[i].store(0u, std::memory_order_relaxed);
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
  const size_t words = AlignUp(payload_size, sizeof(uint32_t)) / sizeof(uint32_t);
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
    hdr->reserved_u32.store(0u, std::memory_order_relaxed);

    auto *pw = reinterpret_cast<std::atomic<uint32_t> *>(slot + payload_off);
    for (size_t w = 0; w < words; ++w) {
      ::new (pw + w) std::atomic<uint32_t>(0u);
    }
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
  uint32_t qd = 0, ps = 0, poff = 0, stride = 0;
  size_t total = 0;
  if (!ComputeGeometry(cfg, &qd, &ps, &poff, &stride, &total)) {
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

  uint32_t qdepth = 0, phys_slots = 0, payload_off = 0, stride = 0;
  size_t required = 0;
  if (!ComputeGeometry(cfg, &qdepth, &phys_slots, &payload_off, &stride,
                       &required)) {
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
    // Verify existing contract matches before bumping epoch; if mismatched,
    // reformat cleanly because zero live holders exist (`was_abandoned`).
    const uint32_t prev_epoch = hot->epoch.load(std::memory_order_relaxed);
    next_epoch = (prev_epoch == 0u || prev_epoch == UINT32_MAX) ? 1u : (prev_epoch + 1u);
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
  contract->type_hash = cfg.type_hash;
  contract->payload_size = cfg.payload_size;
  contract->payload_align = cfg.payload_align;
  contract->queue_depth = qdepth;
  contract->physical_slots = phys_slots;
  contract->slot_stride = stride;
  contract->slot_payload_off = payload_off;
  contract->ring_offset = kRingHeaderBytes;
  contract->pool_offset = 0u;
  contract->total_bytes = static_cast<uint64_t>(required);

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
  hot->sub_slot_mask.store(0u, std::memory_order_relaxed);
  for (size_t i = 0; i < kMaxRejectNewSubscribers; ++i) {
    hot->sub_cursors[i].store(0u, std::memory_order_relaxed);
  }

  ResetAllSlots(region.data, kRingHeaderBytes, phys_slots, stride, payload_off,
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
      contract->ring_offset != kRingHeaderBytes ||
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
        contract->durability != static_cast<uint8_t>(expected_cfg.durability)) {
      return UMX_ERR_QOS_MISMATCH;
    }
  }

  base_ = region.data;
  size_ = region.size;
  contract_ = contract;
  hot_ = hot;
  return UMX_OK;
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
  writer_pid_ = CurrentProcessId();
  cached_min_seq_ = RefreshMinReaderSeq(
      ring_.hot()->write_seq.load(std::memory_order_acquire) & detail::kSeqMask);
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

uint32_t InlineWriter::RefreshMinReaderSeq(uint32_t cur_write) const noexcept {
  const auto *hot = ring_.hot();
  const uint32_t mask = hot->sub_slot_mask.load(std::memory_order_acquire);
  if (mask == 0u) {
    return hot->floor_seq.load(std::memory_order_acquire) & detail::kSeqMask;
  }

  bool have_min = false;
  uint32_t max_lag = 0u;
  uint32_t min_seq = cur_write;
  for (size_t i = 0; i < kMaxRejectNewSubscribers; ++i) {
    if ((mask & (1u << i)) != 0u) {
      const uint32_t c =
          hot->sub_cursors[i].load(std::memory_order_acquire) & detail::kSeqMask;
      const uint32_t lag = detail::SeqDiff(cur_write, c);
      if (lag < detail::kSeqHalf && (!have_min || lag > max_lag)) {
        max_lag = lag;
        min_seq = c;
        have_min = true;
      }
    }
  }
  return have_min ? min_seq : cur_write;
}

umx_err InlineWriter::ClaimNextSeq(uint32_t *out_seq) noexcept {
  const auto *contract = ring_.contract();
  auto *hot = ring_.hot();

  if (contract->overflow_policy ==
      static_cast<uint8_t>(OverflowPolicy::kOverwriteOldest)) {
    *out_seq =
        hot->write_seq.fetch_add(1u, std::memory_order_acq_rel) & detail::kSeqMask;
    return UMX_OK;
  }

  // RejectNew: early capacity precheck with cached_min_seq_ before claiming write_seq.
  uint32_t cur_raw = hot->write_seq.load(std::memory_order_acquire);
  for (;;) {
    const uint32_t cur_seq = cur_raw & detail::kSeqMask;
    if (detail::SeqDiff(cur_seq, cached_min_seq_) >= contract->queue_depth) {
      cached_min_seq_ = RefreshMinReaderSeq(cur_seq);
      if (detail::SeqDiff(cur_seq, cached_min_seq_) >= contract->queue_depth) {
        return UMX_ERR_FULL;
      }
    }

    const uint32_t phys = cur_seq & (contract->physical_slots - 1u);
    const auto *slot_hdr =
        reinterpret_cast<const InlineSlotHeader *>(ring_.SlotPtr(phys));
    const uint32_t cur_tag = slot_hdr->slot_tag.load(std::memory_order_acquire);
    if (detail::SlotTagState(cur_tag) == detail::kSlotWriting) {
      const uint32_t wpid = slot_hdr->writer_pid.load(std::memory_order_acquire);
      if (wpid == 0u || wpid == writer_pid_ || !IsProcessDead(wpid)) {
        return UMX_ERR_BUSY;
      }
    }

    if (hot->write_seq.compare_exchange_weak(cur_raw, cur_raw + 1u,
                                             std::memory_order_acq_rel,
                                             std::memory_order_acquire)) {
      *out_seq = cur_seq;
      return UMX_OK;
    }
    pal::CpuRelax();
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
  auto *payload_words = reinterpret_cast<std::atomic<uint32_t> *>(
      slot + contract->slot_payload_off);

  // Acq-rel RMW guarantees `kSlotWriting` is visible before any subsequent
  // envelope/payload stores on out-of-order CPUs (e.g. ARM64).
  hdr->slot_tag.exchange(detail::MakeSlotTag(seq, detail::kSlotWriting),
                         std::memory_order_acq_rel);
  hdr->writer_pid.store(writer_pid_, std::memory_order_release);

  const uint64_t now_ns = pal::MonotonicTimeNs();
  const uint64_t eff_stamp = (stamp_ns != 0u) ? stamp_ns : now_ns;
  const uint32_t epoch = hot->epoch.load(std::memory_order_relaxed);

  StoreSlotEnvelope(hdr, epoch, now_ns, eff_stamp, source_id_, flags);
  WritePayloadAtomic(payload_words, data, contract->payload_size);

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
  auto *payload_words = reinterpret_cast<std::atomic<uint32_t> *>(
      slot + contract->slot_payload_off);

  hdr->slot_tag.exchange(detail::MakeSlotTag(seq, detail::kSlotWriting),
                         std::memory_order_acq_rel);
  hdr->writer_pid.store(writer_pid_, std::memory_order_release);

  const uint64_t now_ns = pal::MonotonicTimeNs();
  StoreSlotEnvelope(hdr, hot->epoch.load(std::memory_order_relaxed), now_ns,
                    now_ns, source_id_, 0u);
  ZeroPayloadAtomic(payload_words, contract->payload_size);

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
      epoch_(other.epoch_),
      next_seq_(other.next_seq_),
      dropped_count_(other.dropped_count_),
      reader_pid_(other.reader_pid_),
      cursor_slot_(other.cursor_slot_),
      registered_(other.registered_),
      has_stall_timer_(other.has_stall_timer_),
      stalled_seq_(other.stalled_seq_),
      stall_since_ns_(other.stall_since_ns_) {
  other.ring_ = InlineRing{};
  other.cursor_slot_ = -1;
  other.registered_ = false;
  other.has_stall_timer_ = false;
}

InlineReader &InlineReader::operator=(InlineReader &&other) noexcept {
  if (this != &other) {
    Close();
    ring_ = other.ring_;
    policy_ = other.policy_;
    epoch_ = other.epoch_;
    next_seq_ = other.next_seq_;
    dropped_count_ = other.dropped_count_;
    reader_pid_ = other.reader_pid_;
    cursor_slot_ = other.cursor_slot_;
    registered_ = other.registered_;
    has_stall_timer_ = other.has_stall_timer_;
    stalled_seq_ = other.stalled_seq_;
    stall_since_ns_ = other.stall_since_ns_;
    other.ring_ = InlineRing{};
    other.cursor_slot_ = -1;
    other.registered_ = false;
    other.has_stall_timer_ = false;
  }
  return *this;
}

void InlineReader::SyncCursorForCurrentEpoch() noexcept {
  auto *hot = ring_.hot();
  const auto *contract = ring_.contract();
  epoch_ = hot->epoch.load(std::memory_order_acquire);
  has_stall_timer_ = false;

  const uint32_t cur_write =
      hot->write_seq.load(std::memory_order_acquire) & detail::kSeqMask;
  const uint32_t pub_cnt = hot->published_count.load(std::memory_order_acquire);

  if (contract->durability ==
          static_cast<uint8_t>(Durability::kTransientLocal) &&
      pub_cnt > 0u) {
    if (contract->overflow_policy ==
        static_cast<uint8_t>(OverflowPolicy::kRejectNew)) {
      // Late joiner on RejectNew + TransientLocal consumes queued unconsumed items
      // (or at least the most recent sample if all prior items were already read).
      const uint32_t floor =
          hot->floor_seq.load(std::memory_order_acquire) & detail::kSeqMask;
      if (detail::SeqDiff(cur_write, floor) > 0u &&
          detail::SeqDiff(cur_write, floor) <= contract->queue_depth) {
        next_seq_ = floor;
      } else {
        next_seq_ = hot->latest_seq.load(std::memory_order_acquire) & detail::kSeqMask;
      }
    } else {
      next_seq_ = hot->latest_seq.load(std::memory_order_acquire) & detail::kSeqMask;
    }
  } else {
    next_seq_ = cur_write;
  }
}

void InlineReader::PublishReaderCursor() noexcept {
  auto *hot = ring_.hot();
  if (cursor_slot_ >= 0) {
    hot->sub_cursors[cursor_slot_].store(next_seq_, std::memory_order_release);
  }
  // Also advance floor_seq monotonically for single/late-subscriber handoff.
  uint32_t cur_floor = hot->floor_seq.load(std::memory_order_relaxed);
  while (detail::SeqAfter(next_seq_, cur_floor & detail::kSeqMask)) {
    if (hot->floor_seq.compare_exchange_weak(cur_floor, next_seq_,
                                             std::memory_order_release,
                                             std::memory_order_relaxed)) {
      break;
    }
  }
}

umx_err InlineReader::Bind(const InlineRing &ring,
                           ConsumePolicy policy) noexcept {
  if (!ring.valid()) {
    return UMX_ERR_INVALID;
  }
  Close();
  ring_ = ring;
  policy_ = policy;
  dropped_count_ = 0u;
  reader_pid_ = CurrentProcessId();
  SyncCursorForCurrentEpoch();

  auto *hot = ring_.hot();
  if (ring_.contract()->overflow_policy ==
      static_cast<uint8_t>(OverflowPolicy::kRejectNew)) {
    uint32_t mask = hot->sub_slot_mask.load(std::memory_order_acquire);
    for (;;) {
      int free_bit = -1;
      for (size_t i = 0; i < kMaxRejectNewSubscribers; ++i) {
        if ((mask & (1u << i)) == 0u) {
          free_bit = static_cast<int>(i);
          break;
        }
      }
      if (free_bit < 0) {
        ring_ = InlineRing{};
        return UMX_ERR_BUSY;  // Exceeded max RejectNew concurrent subscribers
      }
      hot->sub_cursors[free_bit].store(next_seq_, std::memory_order_release);
      if (hot->sub_slot_mask.compare_exchange_weak(
              mask, mask | (1u << free_bit), std::memory_order_acq_rel,
              std::memory_order_acquire)) {
        cursor_slot_ = static_cast<int8_t>(free_bit);
        break;
      }
    }
  }

  hot->active_subs.fetch_add(1u, std::memory_order_acq_rel);
  registered_ = true;
  return UMX_OK;
}

void InlineReader::Close() noexcept {
  if (registered_ && ring_.valid()) {
    auto *hot = ring_.hot();
    if (cursor_slot_ >= 0) {
      hot->sub_slot_mask.fetch_and(~(1u << cursor_slot_),
                                   std::memory_order_acq_rel);
      cursor_slot_ = -1;
    }
    hot->active_subs.fetch_sub(1u, std::memory_order_acq_rel);
  }
  registered_ = false;
  has_stall_timer_ = false;
  ring_ = InlineRing{};
}

bool InlineReader::HasData() const noexcept {
  if (!valid()) return false;
  const auto *contract = ring_.contract();
  const auto *hot = ring_.hot();
  if (hot->epoch.load(std::memory_order_acquire) != epoch_) {
    return hot->published_count.load(std::memory_order_acquire) > 0u &&
           contract->durability ==
               static_cast<uint8_t>(Durability::kTransientLocal);
  }
  if (hot->published_count.load(std::memory_order_acquire) == 0u) {
    return false;
  }
  if (policy_ == ConsumePolicy::kLatest) {
    const uint32_t latest =
        hot->latest_seq.load(std::memory_order_acquire) & detail::kSeqMask;
    const uint32_t after_latest = (latest + 1u) & detail::kSeqMask;
    return detail::SeqAfter(after_latest, next_seq_);
  }

  const uint32_t cur_write =
      hot->write_seq.load(std::memory_order_acquire) & detail::kSeqMask;
  const uint32_t avail = detail::SeqDiff(cur_write, next_seq_);
  if (avail == 0u || avail >= detail::kSeqHalf) {
    return false;
  }

  uint32_t start_seq = next_seq_;
  uint32_t count = avail;
  if (avail > contract->queue_depth) {
    start_seq = (cur_write - contract->queue_depth) & detail::kSeqMask;
    count = contract->queue_depth;
  }
  for (uint32_t i = 0; i < count; ++i) {
    const uint32_t s = (start_seq + i) & detail::kSeqMask;
    const uint32_t phys = s & (contract->physical_slots - 1u);
    const auto *hdr = reinterpret_cast<const InlineSlotHeader *>(ring_.SlotPtr(phys));
    const uint32_t tag = hdr->slot_tag.load(std::memory_order_acquire);
    if (tag == detail::MakeSlotTag(s, detail::kSlotCommitted)) {
      return true;
    }
    if (tag != detail::MakeSlotTag(s, detail::kSlotDiscarded)) {
      // Uncommitted head-of-line slot; readable only if already past stall window.
      break;
    }
  }
  return false;
}

umx_err InlineReader::TryTake(void *dst, SampleMeta *meta_out) noexcept {
  if (!valid() || !dst) {
    return UMX_ERR_INVALID;
  }

  const auto *contract = ring_.contract();
  auto *hot = ring_.hot();

  // Seamless reconnect if an abandoned SHM segment was taken over under a new epoch.
  if (UMX_UNLIKELY(hot->epoch.load(std::memory_order_acquire) != epoch_)) {
    SyncCursorForCurrentEpoch();
    if (cursor_slot_ >= 0) {
      hot->sub_cursors[cursor_slot_].store(next_seq_, std::memory_order_release);
    }
  }

  if (hot->published_count.load(std::memory_order_acquire) == 0u) {
    return UMX_ERR_EMPTY;
  }

  if (policy_ == ConsumePolicy::kLatest) {
    for (int retry = 0; retry < 8; ++retry) {
      const uint32_t latest =
          hot->latest_seq.load(std::memory_order_acquire) & detail::kSeqMask;
      const uint32_t after_latest = (latest + 1u) & detail::kSeqMask;
      if (!detail::SeqAfter(after_latest, next_seq_)) {
        return UMX_ERR_EMPTY;
      }

      const uint32_t phys = latest & (contract->physical_slots - 1u);
      const uint8_t *slot = ring_.SlotPtr(phys);
      const auto *hdr = reinterpret_cast<const InlineSlotHeader *>(slot);
      const uint32_t expected_tag =
          detail::MakeSlotTag(latest, detail::kSlotCommitted);

      const uint32_t tag1 = hdr->slot_tag.load(std::memory_order_acquire);
      if (tag1 != expected_tag) {
        pal::CpuRelax();
        continue;
      }

      const auto *payload_words =
          reinterpret_cast<const std::atomic<uint32_t> *>(
              slot + contract->slot_payload_off);
      ReadPayloadAtomic(dst, payload_words, contract->payload_size);
      LoadSlotEnvelope(hdr, latest, contract->payload_size, meta_out);

      if (!VerifySlotTagAfterRead(hdr, expected_tag)) {
        pal::CpuRelax();
        continue;
      }

      const uint32_t skipped = detail::SeqDiff(latest, next_seq_);
      if (skipped > 0u && skipped < detail::kSeqHalf) {
        dropped_count_ += skipped;
      }
      next_seq_ = after_latest;
      PublishReaderCursor();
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
        (contract->overflow_policy ==
         static_cast<uint8_t>(OverflowPolicy::kOverwriteOldest))
            ? contract->queue_depth
            : contract->physical_slots;
    if (avail > max_window) {
      const uint32_t oldest = (cur_write - max_window) & detail::kSeqMask;
      const uint32_t overrun = detail::SeqDiff(oldest, next_seq_);
      dropped_count_ += overrun;
      next_seq_ = oldest;
      has_stall_timer_ = false;
    }

    const uint32_t desired = next_seq_;
    const uint32_t phys = desired & (contract->physical_slots - 1u);
    const uint8_t *slot = ring_.SlotPtr(phys);
    const auto *hdr = reinterpret_cast<const InlineSlotHeader *>(slot);
    const uint32_t expected_committed =
        detail::MakeSlotTag(desired, detail::kSlotCommitted);
    const uint32_t expected_discarded =
        detail::MakeSlotTag(desired, detail::kSlotDiscarded);

    uint32_t tag1 = hdr->slot_tag.load(std::memory_order_acquire);
    if (tag1 == expected_discarded) {
      // Loan was explicitly discarded; advance without counting as overrun drop.
      next_seq_ = (desired + 1u) & detail::kSeqMask;
      has_stall_timer_ = false;
      PublishReaderCursor();
      continue;
    }

    if (tag1 != expected_committed) {
      // If desired is the very newest in-flight slot, writer hasn't finished yet.
      const uint32_t fresh_write =
          hot->write_seq.load(std::memory_order_acquire) & detail::kSeqMask;
      if (detail::SeqDiff(fresh_write, desired) <= 1u) {
        return UMX_ERR_EMPTY;
      }

      // Newer slots exist ahead of `desired`: spin briefly for concurrent MPMC
      // writers, then only skip `desired` once it exceeds kWriterStallTimeoutNs
      // (protecting lossless MPMC from thread preemption while healing SIGKILLs).
      bool became_ready = false;
      for (int spin = 0; spin < 16; ++spin) {
        pal::CpuRelax();
        tag1 = hdr->slot_tag.load(std::memory_order_acquire);
        if (tag1 == expected_committed || tag1 == expected_discarded) {
          became_ready = true;
          break;
        }
      }
      if (!became_ready) {
        if (tag1 == detail::MakeSlotTag(desired, detail::kSlotWriting)) {
          // Deterministic OS process liveness check: never drop a live thread/process,
          // and immediately skip a SIGKILLed peer process without sleeping!
          const uint32_t wpid = hdr->writer_pid.load(std::memory_order_acquire);
          if (wpid == 0u || wpid == reader_pid_ || !IsProcessDead(wpid)) {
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

    const auto *payload_words =
        reinterpret_cast<const std::atomic<uint32_t> *>(
            slot + contract->slot_payload_off);
    ReadPayloadAtomic(dst, payload_words, contract->payload_size);
    LoadSlotEnvelope(hdr, desired, contract->payload_size, meta_out);

    if (!VerifySlotTagAfterRead(hdr, expected_committed)) {
      // Overwritten concurrently during read; loop will re-evaluate cur_write
      // and advance cleanly to the surviving oldest slot.
      continue;
    }

    next_seq_ = (desired + 1u) & detail::kSeqMask;
    has_stall_timer_ = false;
    PublishReaderCursor();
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
