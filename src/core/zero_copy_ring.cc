#include <umx/zero_copy_ring.h>

#include <string.h>

#include "core/consumer_table.h"

namespace umx {

namespace {

constexpr uint32_t kMinQueueDepth = 2u;
constexpr uint32_t kMaxQueueDepth = 2048u;
constexpr uint32_t kMaxPhysSlots = 4096u;
constexpr size_t kMinArenaBytes = 64u;
constexpr size_t kMaxArenaBytes = size_t{1024u} * 1024u * 1024u;  // 1 GiB
constexpr uint32_t kMaxArenaGranules = 1u << 18u;                 // 262,144

// Packed 32-bit prod_state: (head_granule_19b << 13) | prod_seq_13b
constexpr uint32_t kProdSeqBits = 13u;
constexpr uint32_t kProdSeqMask = (1u << kProdSeqBits) - 1u;      // 0x1FFFu (8192)
constexpr uint32_t kGranuleBits = 19u;
constexpr uint32_t kGranuleMask = (1u << kGranuleBits) - 1u;      // 0x7FFFFu (524,288)

// Descriptor lease_state: (gen16 << 16) | (ring_live_bit15) | active_readers_15b
constexpr uint32_t kLeaseReadersMask = 0x7FFFu;
constexpr uint32_t kLeaseRingBit = 0x8000u;

// High bit of ZeroCopySlotDesc::flags marks slot consumed by >= 1 reader.
constexpr uint32_t kDescConsumedBit = 1u << 31u;

// HeldEndpointSlot states
constexpr uint32_t kEpFree = 0u;
constexpr uint32_t kEpBound = 1u;
constexpr uint32_t kEpDetachedWithViews = 2u;
constexpr uint32_t kEpBusy = 3u;

constexpr uint32_t kNoCursorBit = 0xFFFFFFFFu;
constexpr uint32_t kBaseHeadersBytes = sizeof(ChannelContractHeader) +
                                       sizeof(ChannelHotHeader) +
                                       sizeof(ZeroCopyArenaHeader);
#if UMX_ENABLE_SHM
constexpr uint64_t kOrphanPreWriteTimeoutNs = 2000ULL * pal::kNsPerMs;
#endif

struct alignas(64) ZeroCopySlotDesc {
  std::atomic<uint32_t> slot_tag;          // +0:  (seq30 << 2) | state2
  std::atomic<uint32_t> lease_state;       // +4:  (gen16 << 16) | ring_bit15 | readers15
  std::atomic<uint32_t> slot_seq;          // +8:  30-bit sequence for current turn
  std::atomic<uint32_t> payload_offset;    // +12: byte offset from arena base
  std::atomic<uint32_t> actual_len;        // +16: committed payload byte length
  std::atomic<uint32_t> capacity;          // +20: usable reserved byte capacity
  std::atomic<uint32_t> claimed_granules;  // +24: total granules claimed (incl. wrap pad)
  std::atomic<uint32_t> epoch;             // +28: channel epoch
  std::atomic<uint32_t> pub_ns_lo;         // +32: published_ns low 32
  std::atomic<uint32_t> pub_ns_hi;         // +36: published_ns high 32
  std::atomic<uint32_t> stamp_ns_lo;       // +40: stamp_ns low 32
  std::atomic<uint32_t> stamp_ns_hi;       // +44: stamp_ns high 32
  std::atomic<uint32_t> source_id;         // +48: publisher source_id
  std::atomic<uint32_t> flags;             // +52: 16-bit sample flags
  std::atomic<uint32_t> write_end_gran;    // +56: 19-bit head_granule after claim
  std::atomic<uint32_t> writer_pid;        // +60: OS PID for deterministic SIGKILL probe
};

static_assert(sizeof(ZeroCopySlotDesc) == 64,
              "ZeroCopySlotDesc must be exactly 64 bytes");

struct alignas(64) HeldEndpointSlot {
  std::atomic<uint32_t> state;       // +0:  kEpFree / kEpBound / kEpDetachedWithViews / kEpBusy
  std::atomic<uint32_t> owner_id;    // +4:  OS PID (or caller owner_id)
  std::atomic<uint32_t> cursor_bit;  // +8:  RejectNew cursor bit or kNoCursorBit
  std::atomic<uint32_t> reserved0;   // +12
  // Each held entry: (gen16 << 16) | 0x8000u | (phys_idx & 0x7FFFu), 0 = empty
  std::atomic<uint32_t> held[kMaxHeldViewsPerSubscriber];  // +16..47
  uint8_t pad[16];                                         // +48..63
};

static_assert(sizeof(HeldEndpointSlot) == 64,
              "HeldEndpointSlot must be exactly 64 bytes");

constexpr bool IsPowerOfTwo(size_t v) noexcept {
  return v != 0u && (v & (v - 1u)) == 0u;
}

uint32_t RoundUpPow2U32(uint32_t v) noexcept {
  if (v <= 1u) return 1u;
  --v;
  v |= v >> 1u;
  v |= v >> 2u;
  v |= v >> 4u;
  v |= v >> 8u;
  v |= v >> 16u;
  return v + 1u;
}

size_t RoundUpPow2Size(size_t v) noexcept {
  if (v <= 1u) return 1u;
  --v;
  v |= v >> 1u;
  v |= v >> 2u;
  v |= v >> 4u;
  v |= v >> 8u;
  v |= v >> 16u;
#if SIZE_MAX > 0xFFFFFFFFu
  v |= v >> 32u;
#endif
  return v + 1u;
}

uint32_t Log2Pow2(uint32_t v) noexcept {
  uint32_t s = 0u;
  while ((v >> s) > 1u) {
    ++s;
  }
  return s;
}

size_t AlignUp(size_t val, size_t align) noexcept {
  return (val + (align - 1u)) & ~(align - 1u);
}

inline uint32_t PackProdState(uint32_t head_gran, uint32_t seq13) noexcept {
  return ((head_gran & kGranuleMask) << kProdSeqBits) | (seq13 & kProdSeqMask);
}

inline uint32_t UnpackHeadGran(uint32_t state) noexcept {
  return (state >> kProdSeqBits) & kGranuleMask;
}

inline uint32_t UnpackSeq13(uint32_t state) noexcept {
  return state & kProdSeqMask;
}

inline uint32_t NextGen16(uint32_t prev_lease_state) noexcept {
  const uint32_t next = ((prev_lease_state >> 16u) + 1u) & 0xFFFFu;
  return next == 0u ? 1u : next;
}

inline uint32_t MakeHeldToken(uint32_t gen16, uint32_t phys_idx) noexcept {
  return ((gen16 & 0xFFFFu) << 16u) | 0x8000u | (phys_idx & 0x7FFFu);
}

struct ComputedZcLayout {
  uint32_t qdepth;
  uint32_t phys_slots;
  uint32_t consumer_slots;
  uint32_t held_slots;
  uint32_t granule_bytes;
  uint32_t granule_shift;
  uint32_t arena_granules;
  uint32_t max_payload_bytes;
  uint32_t consumer_offset;
  uint32_t ring_offset;
  uint32_t held_offset;
  size_t pool_offset;
  size_t arena_bytes;
  size_t total_bytes;
};

bool ComputeZcGeometry(const ZeroCopyRingConfig &cfg,
                       ComputedZcLayout *out) noexcept {
  if (!IsPowerOfTwo(cfg.payload_align) || cfg.payload_align < 4u ||
      cfg.payload_align > 128u) {
    return false;
  }
  if (cfg.queue_depth == 0u || cfg.queue_depth > kMaxQueueDepth) {
    return false;
  }
  if (cfg.arena_bytes == 0u || cfg.arena_bytes > kMaxArenaBytes) {
    return false;
  }
  if (cfg.max_subscribers == 0u ||
      cfg.max_subscribers > kMaxZeroCopySubscribers) {
    return false;
  }

  const uint32_t consumer_slots =
      (cfg.max_tracked_consumers == 0u)
          ? static_cast<uint32_t>(kDefaultTrackedConsumers)
          : cfg.max_tracked_consumers;
  if (consumer_slots == 0u || consumer_slots > kMaxTrackedConsumers) {
    return false;
  }

  uint32_t qdepth = RoundUpPow2U32(cfg.queue_depth);
  if (qdepth < kMinQueueDepth) {
    qdepth = kMinQueueDepth;
  }
  const uint32_t phys_slots = qdepth * 2u;
  if (phys_slots > kMaxPhysSlots) {
    return false;
  }

  size_t arena_bytes = RoundUpPow2Size(cfg.arena_bytes);
  if (arena_bytes < kMinArenaBytes || arena_bytes > kMaxArenaBytes) {
    return false;
  }

  const uint32_t min_granule =
      static_cast<uint32_t>(arena_bytes >> 18u);  // Ensure <= 2^18 granules
  uint32_t granule_bytes =
      cfg.payload_align > min_granule ? cfg.payload_align : min_granule;
  if (granule_bytes < 8u) {
    granule_bytes = 8u;
  }
  granule_bytes = RoundUpPow2U32(granule_bytes);
  if (arena_bytes < static_cast<size_t>(granule_bytes) * 2u) {
    arena_bytes = static_cast<size_t>(granule_bytes) * 2u;
  }

  const uint32_t max_allowed_payload = static_cast<uint32_t>(arena_bytes >> 1u);
  const uint32_t max_payload =
      (cfg.max_payload_size == 0u) ? max_allowed_payload : cfg.max_payload_size;
  if (max_payload == 0u || max_payload > max_allowed_payload) {
    return false;
  }

  const uint32_t consumer_offset = kBaseHeadersBytes;
  const size_t consumer_bytes =
      static_cast<size_t>(consumer_slots) * sizeof(ConsumerEntry);
  const uint32_t ring_offset =
      static_cast<uint32_t>(AlignUp(consumer_offset + consumer_bytes, 64u));
  const size_t desc_bytes =
      static_cast<size_t>(phys_slots) * sizeof(ZeroCopySlotDesc);
  const size_t held_offset = ring_offset + desc_bytes;
  const size_t held_bytes =
      static_cast<size_t>(cfg.max_subscribers) * sizeof(HeldEndpointSlot);
  const size_t pool_align = cfg.payload_align < 64u ? size_t{64} : cfg.payload_align;
  const size_t pool_offset = AlignUp(held_offset + held_bytes, pool_align);
  if (arena_bytes > SIZE_MAX - pool_offset) {
    return false;
  }

  out->qdepth = qdepth;
  out->phys_slots = phys_slots;
  out->consumer_slots = consumer_slots;
  out->held_slots = cfg.max_subscribers;
  out->granule_bytes = granule_bytes;
  out->granule_shift = Log2Pow2(granule_bytes);
  out->arena_granules =
      static_cast<uint32_t>(arena_bytes >> out->granule_shift);
  out->max_payload_bytes = max_payload;
  out->consumer_offset = consumer_offset;
  out->ring_offset = ring_offset;
  out->held_offset = static_cast<uint32_t>(held_offset);
  out->pool_offset = pool_offset;
  out->arena_bytes = arena_bytes;
  out->total_bytes = pool_offset + arena_bytes;
  return true;
}

void AdvanceSeqMonotonic(std::atomic<uint32_t> *target,
                         uint32_t desired_seq) noexcept {
  uint32_t cur = target->load(std::memory_order_relaxed);
  while (detail::SeqAfter(desired_seq, cur & detail::kSeqMask)) {
    if (target->compare_exchange_weak(cur, desired_seq,
                                      std::memory_order_seq_cst,
                                      std::memory_order_relaxed)) {
      break;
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
    while (detail::SeqAfter(seq, cur & detail::kSeqMask)) {
      if (hot->latest_seq.compare_exchange_weak(cur, seq,
                                                std::memory_order_release,
                                                std::memory_order_relaxed)) {
        break;
      }
    }
  }
  hot->published_count.fetch_add(1u, std::memory_order_seq_cst);
}

void StoreDescEnvelope(ZeroCopySlotDesc *desc, uint32_t epoch, uint64_t pub_ns,
                       uint64_t stamp_ns, uint32_t source_id,
                       uint16_t flags) noexcept {
  desc->epoch.store(epoch, std::memory_order_relaxed);
  desc->pub_ns_lo.store(static_cast<uint32_t>(pub_ns), std::memory_order_relaxed);
  desc->pub_ns_hi.store(static_cast<uint32_t>(pub_ns >> 32u),
                        std::memory_order_relaxed);
  desc->stamp_ns_lo.store(static_cast<uint32_t>(stamp_ns),
                          std::memory_order_relaxed);
  desc->stamp_ns_hi.store(static_cast<uint32_t>(stamp_ns >> 32u),
                          std::memory_order_relaxed);
  desc->source_id.store(source_id, std::memory_order_relaxed);
  desc->flags.store(static_cast<uint32_t>(flags), std::memory_order_relaxed);
}

void LoadDescEnvelope(const ZeroCopySlotDesc *desc, uint32_t seq,
                      uint32_t actual_len, SampleMeta *meta) noexcept {
  const uint64_t pub_lo = desc->pub_ns_lo.load(std::memory_order_relaxed);
  const uint64_t pub_hi = desc->pub_ns_hi.load(std::memory_order_relaxed);
  const uint64_t st_lo = desc->stamp_ns_lo.load(std::memory_order_relaxed);
  const uint64_t st_hi = desc->stamp_ns_hi.load(std::memory_order_relaxed);

  meta->seq = seq;
  meta->epoch = desc->epoch.load(std::memory_order_relaxed);
  meta->published_ns = (pub_hi << 32u) | pub_lo;
  meta->stamp_ns = (st_hi << 32u) | st_lo;
  meta->source_id = desc->source_id.load(std::memory_order_relaxed);
  meta->payload_len = actual_len;
  meta->flags =
      static_cast<uint16_t>(desc->flags.load(std::memory_order_relaxed) & 0xFFFFu);
}

void DecrementLeaseReaderForGen(ZeroCopySlotDesc *desc,
                                uint32_t expected_gen16) noexcept {
  uint32_t ls = desc->lease_state.load(std::memory_order_acquire);
  for (;;) {
    if ((ls >> 16u) != expected_gen16 || (ls & kLeaseReadersMask) == 0u) {
      return;
    }
    if (desc->lease_state.compare_exchange_weak(ls, ls - 1u,
                                                std::memory_order_acq_rel,
                                                std::memory_order_acquire)) {
      return;
    }
  }
}

bool EndpointHasAnyHeldViews(const HeldEndpointSlot *ep) noexcept {
  for (size_t k = 0; k < kMaxHeldViewsPerSubscriber; ++k) {
    if (ep->held[k].load(std::memory_order_acquire) != 0u) {
      return true;
    }
  }
  return false;
}

}  // namespace

// ============================================================================
// ZeroCopyRing
// ============================================================================

uint8_t *ZeroCopyRing::HeldPtr(uint32_t ep_idx) const noexcept {
  return base_ + arena_->held_offset +
         static_cast<size_t>(ep_idx) * sizeof(HeldEndpointSlot);
}

size_t ZeroCopyRing::RequiredBytes(const ZeroCopyRingConfig &cfg) noexcept {
  ComputedZcLayout lay{};
  if (!ComputeZcGeometry(cfg, &lay)) {
    return 0u;
  }
  return lay.total_bytes;
}

umx_err ZeroCopyRing::Init(RegionView region, const ZeroCopyRingConfig &cfg,
                           bool was_abandoned) noexcept {
  if (!region.valid() ||
      (reinterpret_cast<uintptr_t>(region.data) & 63u) != 0u) {
    return UMX_ERR_INVALID;
  }

  ComputedZcLayout lay{};
  if (!ComputeZcGeometry(cfg, &lay)) {
    return UMX_ERR_INVALID;
  }
  if (region.size < lay.total_bytes) {
    return UMX_ERR_NO_MEM;
  }

  auto *contract = reinterpret_cast<ChannelContractHeader *>(region.data);
  auto *hot = reinterpret_cast<ChannelHotHeader *>(
      region.data + sizeof(ChannelContractHeader));
  auto *arena = reinterpret_cast<ZeroCopyArenaHeader *>(
      region.data + sizeof(ChannelContractHeader) + sizeof(ChannelHotHeader));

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
  contract->channel_mode = static_cast<uint8_t>(ChannelMode::kZeroCopy);
  contract->encoding = static_cast<uint8_t>(cfg.encoding);
  contract->scope = static_cast<uint8_t>(cfg.scope);
  contract->overflow_policy = static_cast<uint8_t>(cfg.overflow);
  contract->durability = static_cast<uint8_t>(cfg.durability);
  contract->retention_policy = static_cast<uint8_t>(cfg.retention);
  contract->type_hash = cfg.type_hash;
  contract->payload_size = cfg.max_payload_size;
  contract->payload_align = cfg.payload_align;
  contract->queue_depth = lay.qdepth;
  contract->physical_slots = lay.phys_slots;
  contract->slot_stride = sizeof(ZeroCopySlotDesc);
  contract->slot_payload_off = 0u;
  contract->ring_offset = lay.ring_offset;
  contract->pool_offset = static_cast<uint64_t>(lay.pool_offset);
  contract->total_bytes = static_cast<uint64_t>(lay.total_bytes);
  contract->consumer_table_offset = lay.consumer_offset;
  contract->consumer_table_slots = lay.consumer_slots;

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
      reinterpret_cast<ConsumerEntry *>(region.data + lay.consumer_offset),
      lay.consumer_slots);

  ::new (arena) ZeroCopyArenaHeader{};
  arena->arena_bytes = static_cast<uint32_t>(lay.arena_bytes);
  arena->granule_bytes = lay.granule_bytes;
  arena->granule_shift = lay.granule_shift;
  arena->arena_granules = lay.arena_granules;
  arena->held_offset = lay.held_offset;
  arena->held_slots = lay.held_slots;
  arena->desc_mask = lay.phys_slots - 1u;
  arena->max_payload_bytes = lay.max_payload_bytes;
  arena->prod_state.store(0u, std::memory_order_relaxed);
  arena->release_seq13.store(0u, std::memory_order_relaxed);
  arena->tail_granules.store(0u, std::memory_order_relaxed);
  arena->oldest_ring_seq.store(0u, std::memory_order_relaxed);

  // Initialize descriptor slots: slot i begins at 30-bit sequence i.
  for (uint32_t i = 0; i < lay.phys_slots; ++i) {
    uint8_t *p = region.data + lay.ring_offset +
                 static_cast<size_t>(i) * sizeof(ZeroCopySlotDesc);
    auto *desc = ::new (p) ZeroCopySlotDesc{};
    desc->slot_tag.store(detail::MakeSlotTag(i, detail::kSlotEmpty),
                         std::memory_order_relaxed);
    desc->lease_state.store(1u << 16u, std::memory_order_relaxed);
    desc->slot_seq.store(i, std::memory_order_relaxed);
    desc->payload_offset.store(0u, std::memory_order_relaxed);
    desc->actual_len.store(0u, std::memory_order_relaxed);
    desc->capacity.store(0u, std::memory_order_relaxed);
    desc->claimed_granules.store(0u, std::memory_order_relaxed);
    desc->epoch.store(0u, std::memory_order_relaxed);
    desc->pub_ns_lo.store(0u, std::memory_order_relaxed);
    desc->pub_ns_hi.store(0u, std::memory_order_relaxed);
    desc->stamp_ns_lo.store(0u, std::memory_order_relaxed);
    desc->stamp_ns_hi.store(0u, std::memory_order_relaxed);
    desc->source_id.store(0u, std::memory_order_relaxed);
    desc->flags.store(0u, std::memory_order_relaxed);
    desc->write_end_gran.store(0u, std::memory_order_relaxed);
    desc->writer_pid.store(0u, std::memory_order_relaxed);
  }

  // Initialize HeldTable endpoint slots.
  for (uint32_t e = 0; e < lay.held_slots; ++e) {
    uint8_t *p = region.data + lay.held_offset +
                 static_cast<size_t>(e) * sizeof(HeldEndpointSlot);
    auto *ep = ::new (p) HeldEndpointSlot{};
    ep->state.store(kEpFree, std::memory_order_relaxed);
    ep->owner_id.store(0u, std::memory_order_relaxed);
    ep->cursor_bit.store(kNoCursorBit, std::memory_order_relaxed);
    ep->reserved0.store(0u, std::memory_order_relaxed);
    for (size_t k = 0; k < kMaxHeldViewsPerSubscriber; ++k) {
      ep->held[k].store(0u, std::memory_order_relaxed);
    }
  }

  hot->ready_flag.store(1u, std::memory_order_release);

  base_ = region.data;
  size_ = region.size;
  contract_ = contract;
  hot_ = hot;
  arena_ = arena;
  return UMX_OK;
}

umx_err ZeroCopyRing::Attach(RegionView region,
                             const ZeroCopyRingConfig &expected_cfg) noexcept {
  if (!region.valid() || region.size < kBaseHeadersBytes ||
      (reinterpret_cast<uintptr_t>(region.data) & 63u) != 0u) {
    return UMX_ERR_INVALID;
  }

  const auto *contract =
      reinterpret_cast<const ChannelContractHeader *>(region.data);
  auto *hot = reinterpret_cast<ChannelHotHeader *>(
      region.data + sizeof(ChannelContractHeader));
  auto *arena = reinterpret_cast<ZeroCopyArenaHeader *>(
      region.data + sizeof(ChannelContractHeader) + sizeof(ChannelHotHeader));

  if (hot->ready_flag.load(std::memory_order_acquire) != 1u ||
      contract->magic != kChannelMagic) {
    return UMX_ERR_CORRUPTED;
  }
  if (contract->protocol_version != kChannelProtocolVersion) {
    return UMX_ERR_VERSION_MISMATCH;
  }
  if (contract->channel_mode != static_cast<uint8_t>(ChannelMode::kZeroCopy)) {
    return UMX_ERR_QOS_MISMATCH;
  }

  // Zero-trust bounds validation on all SHM geometry & offsets!
  const uint32_t expected_ring_off = static_cast<uint32_t>(
      AlignUp(kBaseHeadersBytes +
                  static_cast<size_t>(contract->consumer_table_slots) *
                      sizeof(ConsumerEntry),
              64u));
  if (!IsPowerOfTwo(contract->queue_depth) ||
      contract->queue_depth < kMinQueueDepth ||
      contract->queue_depth > kMaxQueueDepth ||
      !IsPowerOfTwo(contract->physical_slots) ||
      contract->physical_slots < contract->queue_depth ||
      contract->physical_slots > kMaxPhysSlots ||
      contract->slot_stride != sizeof(ZeroCopySlotDesc) ||
      contract->consumer_table_offset != kBaseHeadersBytes ||
      contract->consumer_table_slots == 0u ||
      contract->consumer_table_slots > kMaxTrackedConsumers ||
      contract->retention_policy >
          static_cast<uint8_t>(RetentionPolicy::kAtLeastOneConsumed) ||
      contract->ring_offset != expected_ring_off ||
      !IsPowerOfTwo(arena->arena_bytes) ||
      arena->arena_bytes < kMinArenaBytes ||
      arena->arena_bytes > kMaxArenaBytes ||
      !IsPowerOfTwo(arena->granule_bytes) || arena->granule_bytes < 8u ||
      (1u << arena->granule_shift) != arena->granule_bytes ||
      arena->arena_granules != (arena->arena_bytes >> arena->granule_shift) ||
      arena->arena_granules == 0u || arena->arena_granules > kMaxArenaGranules ||
      arena->desc_mask != (contract->physical_slots - 1u) ||
      arena->held_slots == 0u ||
      arena->held_slots > kMaxZeroCopySubscribers ||
      arena->max_payload_bytes == 0u ||
      arena->max_payload_bytes > (arena->arena_bytes >> 1u)) {
    return UMX_ERR_CORRUPTED;
  }

  const uint64_t expected_held_off =
      static_cast<uint64_t>(contract->ring_offset) +
      static_cast<uint64_t>(contract->physical_slots) * sizeof(ZeroCopySlotDesc);
  const uint64_t held_end =
      expected_held_off +
      static_cast<uint64_t>(arena->held_slots) * sizeof(HeldEndpointSlot);
  if (arena->held_offset != expected_held_off ||
      contract->pool_offset < held_end ||
      (contract->pool_offset & 63u) != 0u) {
    return UMX_ERR_CORRUPTED;
  }

  const uint64_t min_total = contract->pool_offset + arena->arena_bytes;
  if (contract->total_bytes < min_total || region.size < contract->total_bytes) {
    return UMX_ERR_CORRUPTED;
  }

  // Type contract check.
  if ((expected_cfg.type_hash != 0u &&
       contract->type_hash != expected_cfg.type_hash) ||
      (expected_cfg.max_payload_size != 0u &&
       arena->max_payload_bytes < expected_cfg.max_payload_size) ||
      contract->payload_align < expected_cfg.payload_align) {
    return UMX_ERR_TYPE_MISMATCH;
  }

  // QoS check (queue_depth == 0 in expected_cfg accepts creator's QoS).
  if (expected_cfg.queue_depth != 0u) {
    uint32_t exp_qd = RoundUpPow2U32(expected_cfg.queue_depth);
    if (exp_qd < kMinQueueDepth) exp_qd = kMinQueueDepth;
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
  arena_ = arena;
  return UMX_OK;
}

size_t ZeroCopyRing::FreeArenaBytes() const noexcept {
  if (!valid()) return 0u;
  const uint32_t head =
      UnpackHeadGran(arena_->prod_state.load(std::memory_order_acquire));
  const uint32_t tail =
      arena_->tail_granules.load(std::memory_order_acquire) & kGranuleMask;
  const uint32_t used = (head - tail) & kGranuleMask;
  if (used >= arena_->arena_granules) {
    return 0u;
  }
  return static_cast<size_t>(arena_->arena_granules - used)
         << arena_->granule_shift;
}

void ZeroCopyRing::AdvanceConsumedSeq() noexcept {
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
    const uint32_t phys = s & arena_->desc_mask;
    const auto *desc = reinterpret_cast<const ZeroCopySlotDesc *>(DescPtr(phys));
    const uint32_t tag = desc->slot_tag.load(std::memory_order_acquire);
    const uint32_t slot_s = desc->slot_seq.load(std::memory_order_acquire) & detail::kSeqMask;
    const bool consumed =
        (tag == detail::MakeSlotTag(s, detail::kSlotCommitted) &&
         (desc->flags.load(std::memory_order_acquire) & kDescConsumedBit) != 0u);
    const bool discarded =
        (tag == detail::MakeSlotTag(s, detail::kSlotDiscarded)) ||
        detail::SeqAfter(slot_s, s);
    if (consumed || discarded) {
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

bool ZeroCopyRing::TryAdvanceRelease() noexcept {
  if (!valid()) return false;

  const bool is_reject_new =
      contract_->overflow_policy ==
      static_cast<uint8_t>(OverflowPolicy::kRejectNew);
  const bool is_at_least_one =
      contract_->retention_policy ==
      static_cast<uint8_t>(RetentionPolicy::kAtLeastOneConsumed);
  const uint32_t phys_slots = contract_->physical_slots;
  const uint32_t desc_mask = arena_->desc_mask;

  if (is_at_least_one) {
    AdvanceConsumedSeq();
  }

  bool advanced = false;
  for (;;) {
    uint32_t rel13 =
        arena_->release_seq13.load(std::memory_order_acquire) & kProdSeqMask;
    const uint32_t prod13 =
        UnpackSeq13(arena_->prod_state.load(std::memory_order_acquire));
    const uint32_t inflight = (prod13 - rel13) & kProdSeqMask;
    if (inflight == 0u || inflight > phys_slots) {
      return advanced;
    }

    const uint32_t cur_write =
        hot_->write_seq.load(std::memory_order_acquire) & detail::kSeqMask;
    uint32_t min_floor_seq = cur_write;
    const bool has_floor = detail::ComputeBackpressureFloor(
        contract_, hot_, ConsumerTable(), contract_->consumer_table_slots,
        cur_write, &min_floor_seq);

    const uint32_t max_batch = inflight < 32u ? inflight : 32u;
    uint32_t batch = 0u;

    while (batch < max_batch) {
      const uint32_t cand13 = (rel13 + batch) & kProdSeqMask;
      const uint32_t phys = cand13 & desc_mask;
      auto *desc = reinterpret_cast<ZeroCopySlotDesc *>(DescPtr(phys));
      const uint32_t s = desc->slot_seq.load(std::memory_order_acquire);
      const uint32_t tag = desc->slot_tag.load(std::memory_order_acquire);

      if (tag == detail::MakeSlotTag(s, detail::kSlotDiscarded)) {
        ++batch;
        continue;
      }

      if (tag == detail::MakeSlotTag(s, detail::kSlotCommitted)) {
        uint32_t ls = desc->lease_state.load(std::memory_order_acquire);
        if ((ls & kLeaseRingBit) != 0u && has_floor &&
            detail::SeqAfter(min_floor_seq, s)) {
          if (is_reject_new ||
              detail::SeqDiff(cur_write, s) > contract_->queue_depth) {
            AdvanceSeqMonotonic(&arena_->oldest_ring_seq,
                                (s + 1u) & detail::kSeqMask);
            ls = desc->lease_state.fetch_and(~kLeaseRingBit,
                                             std::memory_order_acq_rel) &
                 ~kLeaseRingBit;
          }
        }
        if ((ls & (kLeaseRingBit | kLeaseReadersMask)) == 0u) {
          ++batch;
          continue;
        }
        break;
      }

      // Check for SIGKILLed cross-process writer stuck in kSlotWriting.
      if (tag == detail::MakeSlotTag(s, detail::kSlotWriting) &&
          ((prod13 - cand13) & kProdSeqMask) > 1u) {
        const uint32_t wpid = desc->writer_pid.load(std::memory_order_acquire);
        if (wpid != 0u && detail::IsOsProcessDead(wpid)) {
          uint32_t exp_tag = tag;
          if (desc->slot_tag.compare_exchange_strong(
                  exp_tag, detail::MakeSlotTag(s, detail::kSlotDiscarded),
                  std::memory_order_acq_rel, std::memory_order_acquire)) {
            ++batch;
            continue;
          }
        }
      }
      break;
    }

    if (batch == 0u) {
      return advanced;
    }

    const uint32_t next_rel13 = (rel13 + batch) & kProdSeqMask;
    uint32_t expected_rel = rel13;
    if (!arena_->release_seq13.compare_exchange_strong(
            expected_rel, next_rel13, std::memory_order_acq_rel,
            std::memory_order_acquire)) {
      continue;
    }

    advanced = true;
    uint32_t total_granules = 0u;
    for (uint32_t i = 0; i < batch; ++i) {
      const uint32_t phys = ((rel13 + i) & kProdSeqMask) & desc_mask;
      const auto *desc =
          reinterpret_cast<const ZeroCopySlotDesc *>(DescPtr(phys));
      total_granules += desc->claimed_granules.load(std::memory_order_relaxed);
    }

    if (total_granules != 0u) {
      // 2^32 is an exact multiple of 2^19, so fetch_add preserves mod-2^19 state.
      arena_->tail_granules.fetch_add(total_granules, std::memory_order_release);
    }

    for (uint32_t i = 0; i < batch; ++i) {
      const uint32_t phys = ((rel13 + i) & kProdSeqMask) & desc_mask;
      auto *desc = reinterpret_cast<ZeroCopySlotDesc *>(DescPtr(phys));
      const uint32_t cur_s = desc->slot_seq.load(std::memory_order_relaxed);
      const uint32_t next_s = (cur_s + phys_slots) & detail::kSeqMask;
      desc->slot_seq.store(next_s, std::memory_order_release);
      desc->slot_tag.store(detail::MakeSlotTag(next_s, detail::kSlotEmpty),
                           std::memory_order_release);
    }
  }
}

uint32_t ZeroCopyRing::ReclaimOwner(uint32_t dead_owner_id) noexcept {
  if (!valid() || dead_owner_id == 0u) {
    return 0u;
  }

  uint32_t reclaimed = 0u;
  for (uint32_t e = 0; e < arena_->held_slots; ++e) {
    auto *ep = reinterpret_cast<HeldEndpointSlot *>(HeldPtr(e));
    uint32_t st = ep->state.load(std::memory_order_acquire);
    if (st != kEpBound && st != kEpDetachedWithViews) {
      continue;
    }
    if (ep->owner_id.load(std::memory_order_acquire) != dead_owner_id) {
      continue;
    }
    if (!ep->state.compare_exchange_strong(st, kEpBusy,
                                           std::memory_order_acq_rel,
                                           std::memory_order_acquire)) {
      continue;
    }

    // Re-check owner_id after acquiring exclusive kEpBusy lock on this slot.
    if (ep->owner_id.load(std::memory_order_relaxed) != dead_owner_id) {
      ep->state.store(st, std::memory_order_release);
      continue;
    }

    for (size_t k = 0; k < kMaxHeldViewsPerSubscriber; ++k) {
      const uint32_t tok = ep->held[k].exchange(0u, std::memory_order_acq_rel);
      if (tok != 0u) {
        const uint32_t gen16 = (tok >> 16u) & 0xFFFFu;
        const uint32_t phys = tok & 0x7FFFu;
        if (phys < contract_->physical_slots) {
          auto *desc = reinterpret_cast<ZeroCopySlotDesc *>(DescPtr(phys));
          DecrementLeaseReaderForGen(desc, gen16);
        }
      }
    }

    if (st == kEpBound) {
      const uint32_t cbit = ep->cursor_bit.load(std::memory_order_relaxed);
      if (cbit < contract_->consumer_table_slots) {
        detail::ConsumerTableUnbind(hot_, ConsumerTable(),
                                    contract_->consumer_table_slots,
                                    static_cast<int8_t>(cbit), dead_owner_id);
      }
      detail::SubClampedAtomic(&hot_->active_subs, 1u);
    }

    ep->owner_id.store(0u, std::memory_order_relaxed);
    ep->cursor_bit.store(kNoCursorBit, std::memory_order_relaxed);
    ep->state.store(kEpFree, std::memory_order_release);
    ++reclaimed;
  }

  if (reclaimed > 0u) {
    (void)TryAdvanceRelease();
  }
  return reclaimed;
}

uint32_t ZeroCopyRing::ReclaimStaleEndpoints() noexcept {
  if (!valid() ||
      contract_->scope == static_cast<uint8_t>(Scope::kProcess)) {
    return 0u;
  }
  uint32_t total = 0u;
  for (uint32_t e = 0; e < arena_->held_slots; ++e) {
    const auto *ep = reinterpret_cast<const HeldEndpointSlot *>(HeldPtr(e));
    const uint32_t st = ep->state.load(std::memory_order_acquire);
    if (st != kEpBound && st != kEpDetachedWithViews) {
      continue;
    }
    const uint32_t pid = ep->owner_id.load(std::memory_order_acquire);
    if (detail::IsOsProcessDead(pid)) {
      total += ReclaimOwner(pid);
    }
  }
  return total;
}

// ============================================================================
// ZeroCopyLoan
// ============================================================================

ZeroCopyLoan::ZeroCopyLoan(ZeroCopyLoan &&other) noexcept
    : ring_(other.ring_),
      desc_ptr_(other.desc_ptr_),
      payload_(other.payload_),
      capacity_(other.capacity_),
      seq_(other.seq_),
      next_seq13_(other.next_seq13_),
      source_id_(other.source_id_) {
  other.ring_ = ZeroCopyRing{};
  other.desc_ptr_ = nullptr;
  other.payload_ = nullptr;
  other.capacity_ = 0u;
}

ZeroCopyLoan &ZeroCopyLoan::operator=(ZeroCopyLoan &&other) noexcept {
  if (this != &other) {
    Discard();
    ring_ = other.ring_;
    desc_ptr_ = other.desc_ptr_;
    payload_ = other.payload_;
    capacity_ = other.capacity_;
    seq_ = other.seq_;
    next_seq13_ = other.next_seq13_;
    source_id_ = other.source_id_;
    other.ring_ = ZeroCopyRing{};
    other.desc_ptr_ = nullptr;
    other.payload_ = nullptr;
    other.capacity_ = 0u;
  }
  return *this;
}

umx_err ZeroCopyLoan::Send(uint32_t actual_len, uint64_t stamp_ns,
                           uint16_t flags) noexcept {
  if (!valid() || actual_len > capacity_) {
    return UMX_ERR_INVALID;
  }

  auto *desc = reinterpret_cast<ZeroCopySlotDesc *>(desc_ptr_);
  auto *hot = ring_.hot();
  auto *arena = ring_.arena();
  const auto *contract = ring_.contract();

  // Shrink-on-Send: if actual_len uses fewer granules than reserved capacity and
  // no concurrent writer allocated behind us, rewind head_granule immediately!
  const uint32_t gbytes = arena->granule_bytes;
  const uint32_t gshift = arena->granule_shift;
  const uint32_t cap_granules = capacity_ >> gshift;
  const uint32_t act_granules =
      actual_len == 0u
          ? 1u
          : static_cast<uint32_t>(AlignUp(actual_len, gbytes) >> gshift);

  if (act_granules < cap_granules) {
    const uint32_t saved = cap_granules - act_granules;
    const uint32_t end_gran =
        desc->write_end_gran.load(std::memory_order_relaxed);
    const uint32_t rewound_gran = (end_gran - saved) & kGranuleMask;
    uint32_t expected_prod = PackProdState(end_gran, next_seq13_);
    const uint32_t desired_prod = PackProdState(rewound_gran, next_seq13_);
    if (arena->prod_state.compare_exchange_strong(expected_prod, desired_prod,
                                                  std::memory_order_acq_rel,
                                                  std::memory_order_acquire)) {
      const uint32_t old_claimed =
          desc->claimed_granules.load(std::memory_order_relaxed);
      desc->claimed_granules.store(old_claimed - saved,
                                   std::memory_order_relaxed);
      desc->capacity.store(act_granules << gshift, std::memory_order_relaxed);
    }
  }

  const uint64_t now_ns = pal::MonotonicTimeNs();
  const uint64_t eff_stamp = (stamp_ns != 0u) ? stamp_ns : now_ns;
  const uint32_t epoch = hot->epoch.load(std::memory_order_relaxed);

  desc->actual_len.store(actual_len, std::memory_order_relaxed);
  StoreDescEnvelope(desc, epoch, now_ns, eff_stamp, source_id_, flags);

  const uint32_t gen16 =
      NextGen16(desc->lease_state.load(std::memory_order_relaxed));
  desc->lease_state.exchange((gen16 << 16u) | kLeaseRingBit,
                             std::memory_order_seq_cst);
  desc->slot_tag.store(detail::MakeSlotTag(seq_, detail::kSlotCommitted),
                       std::memory_order_release);

  AdvanceSeqMonotonic(&hot->write_seq, (seq_ + 1u) & detail::kSeqMask);
  PublishLatestSeq(hot, seq_);
  NotifyChannel(hot, contract->scope != UMX_SCOPE_PROCESS);

  if (contract->overflow_policy ==
      static_cast<uint8_t>(OverflowPolicy::kOverwriteOldest)) {
    const uint32_t cur_write =
        hot->write_seq.load(std::memory_order_acquire) & detail::kSeqMask;
    uint32_t min_floor = cur_write;
    const bool has_floor = detail::ComputeBackpressureFloor(
        contract, hot, ring_.ConsumerTable(), contract->consumer_table_slots,
        cur_write, &min_floor);

    // Dekker check: if concurrent writers already pushed oldest_ring_seq past seq_
    // and seq_ is not protected by any strict consumer/retention floor, clear kLeaseRingBit.
    const uint32_t cur_oldest =
        arena->oldest_ring_seq.load(std::memory_order_seq_cst) & detail::kSeqMask;
    if (detail::SeqAfter(cur_oldest, seq_) &&
        (!has_floor || detail::SeqAfter(min_floor, seq_))) {
      desc->lease_state.fetch_and(~kLeaseRingBit, std::memory_order_seq_cst);
    }

    // Enforce logical queue_depth window on OverwriteOldest (respecting any active
    // strict subscriber or kAtLeastOneConsumed floor).
    uint32_t oldest =
        arena->oldest_ring_seq.load(std::memory_order_acquire) & detail::kSeqMask;
    if (detail::SeqDiff(cur_write, oldest) > contract->queue_depth) {
      uint32_t target_oldest =
          (cur_write - contract->queue_depth) & detail::kSeqMask;
      if (has_floor && detail::SeqAfter(target_oldest, min_floor)) {
        target_oldest = min_floor;
      }
      if (detail::SeqAfter(target_oldest, oldest)) {
        AdvanceSeqMonotonic(&arena->oldest_ring_seq, target_oldest);
        while (detail::SeqAfter(target_oldest, oldest)) {
          const uint32_t phys = oldest & arena->desc_mask;
          auto *old_desc = reinterpret_cast<ZeroCopySlotDesc *>(ring_.DescPtr(phys));
          if (old_desc->slot_seq.load(std::memory_order_acquire) == oldest) {
            old_desc->lease_state.fetch_and(~kLeaseRingBit,
                                            std::memory_order_seq_cst);
          }
          oldest = (oldest + 1u) & detail::kSeqMask;
        }
      }
    }
    (void)ring_.TryAdvanceRelease();
  }

  ring_ = ZeroCopyRing{};
  desc_ptr_ = nullptr;
  payload_ = nullptr;
  capacity_ = 0u;
  return UMX_OK;
}

void ZeroCopyLoan::Discard() noexcept {
  if (!valid()) return;

  auto *desc = reinterpret_cast<ZeroCopySlotDesc *>(desc_ptr_);
  desc->actual_len.store(0u, std::memory_order_relaxed);
  const uint32_t gen16 =
      NextGen16(desc->lease_state.load(std::memory_order_relaxed));
  desc->lease_state.store(gen16 << 16u, std::memory_order_release);
  desc->slot_tag.store(detail::MakeSlotTag(seq_, detail::kSlotDiscarded),
                       std::memory_order_release);
  AdvanceSeqMonotonic(&ring_.hot()->write_seq, (seq_ + 1u) & detail::kSeqMask);
  if (ring_.contract()->retention_policy ==
      static_cast<uint8_t>(RetentionPolicy::kAtLeastOneConsumed)) {
    ring_.AdvanceConsumedSeq();
  }
  (void)ring_.TryAdvanceRelease();

  ring_ = ZeroCopyRing{};
  desc_ptr_ = nullptr;
  payload_ = nullptr;
  capacity_ = 0u;
}

// ============================================================================
// SampleView
// ============================================================================

SampleView::SampleView(SampleView &&other) noexcept
    : ring_(other.ring_),
      desc_ptr_(other.desc_ptr_),
      data_(other.data_),
      meta_(other.meta_),
      held_token_(other.held_token_),
      ep_slot_(other.ep_slot_),
      held_idx_(other.held_idx_) {
  other.ring_ = ZeroCopyRing{};
  other.desc_ptr_ = nullptr;
  other.data_ = nullptr;
  other.held_token_ = 0u;
  other.ep_slot_ = -1;
  other.held_idx_ = -1;
}

SampleView &SampleView::operator=(SampleView &&other) noexcept {
  if (this != &other) {
    Release();
    ring_ = other.ring_;
    desc_ptr_ = other.desc_ptr_;
    data_ = other.data_;
    meta_ = other.meta_;
    held_token_ = other.held_token_;
    ep_slot_ = other.ep_slot_;
    held_idx_ = other.held_idx_;
    other.ring_ = ZeroCopyRing{};
    other.desc_ptr_ = nullptr;
    other.data_ = nullptr;
    other.held_token_ = 0u;
    other.ep_slot_ = -1;
    other.held_idx_ = -1;
  }
  return *this;
}

void SampleView::Release() noexcept {
  if (!valid()) return;

  bool should_dec_lease = true;
  if (ep_slot_ >= 0 && held_idx_ >= 0 && held_token_ != 0u) {
    auto *ep = reinterpret_cast<HeldEndpointSlot *>(
        ring_.HeldPtr(static_cast<uint32_t>(ep_slot_)));
    uint32_t expected = held_token_;
    if (!ep->held[held_idx_].compare_exchange_strong(
            expected, 0u, std::memory_order_acq_rel,
            std::memory_order_acquire)) {
      // Already reclaimed by ReclaimOwner / ReclaimStaleEndpoints.
      should_dec_lease = false;
    } else if (ep->state.load(std::memory_order_acquire) ==
               kEpDetachedWithViews) {
      if (!EndpointHasAnyHeldViews(ep)) {
        uint32_t exp_st = kEpDetachedWithViews;
        if (ep->state.compare_exchange_strong(exp_st, kEpBusy,
                                              std::memory_order_acq_rel,
                                              std::memory_order_acquire)) {
          if (!EndpointHasAnyHeldViews(ep)) {
            ep->owner_id.store(0u, std::memory_order_relaxed);
            ep->cursor_bit.store(kNoCursorBit, std::memory_order_relaxed);
            ep->state.store(kEpFree, std::memory_order_release);
          } else {
            ep->state.store(kEpDetachedWithViews, std::memory_order_release);
          }
        }
      }
    }
  }

  if (should_dec_lease) {
    auto *desc = reinterpret_cast<ZeroCopySlotDesc *>(desc_ptr_);
    const uint32_t prev =
        desc->lease_state.fetch_sub(1u, std::memory_order_acq_rel);
    if (((prev - 1u) & (kLeaseRingBit | kLeaseReadersMask)) == 0u ||
        ring_.contract()->overflow_policy ==
            static_cast<uint8_t>(OverflowPolicy::kRejectNew) ||
        ring_.contract()->retention_policy ==
            static_cast<uint8_t>(RetentionPolicy::kAtLeastOneConsumed) ||
        ring_.hot()->strict_mask.load(std::memory_order_acquire) != 0u) {
      (void)ring_.TryAdvanceRelease();
    }
  }

  ring_ = ZeroCopyRing{};
  desc_ptr_ = nullptr;
  data_ = nullptr;
  held_token_ = 0u;
  ep_slot_ = -1;
  held_idx_ = -1;
}

// ============================================================================
// ZeroCopyWriter
// ============================================================================

ZeroCopyWriter::ZeroCopyWriter(ZeroCopyWriter &&other) noexcept
    : ring_(other.ring_),
      source_id_(other.source_id_),
      writer_pid_(other.writer_pid_),
      cached_tail_gran_(other.cached_tail_gran_),
      cached_min_seq_(other.cached_min_seq_),
      cached_strict_mask_(other.cached_strict_mask_),
      registered_(other.registered_) {
  other.ring_ = ZeroCopyRing{};
  other.registered_ = false;
}

ZeroCopyWriter &ZeroCopyWriter::operator=(ZeroCopyWriter &&other) noexcept {
  if (this != &other) {
    Close();
    ring_ = other.ring_;
    source_id_ = other.source_id_;
    writer_pid_ = other.writer_pid_;
    cached_tail_gran_ = other.cached_tail_gran_;
    cached_min_seq_ = other.cached_min_seq_;
    cached_strict_mask_ = other.cached_strict_mask_;
    registered_ = other.registered_;
    other.ring_ = ZeroCopyRing{};
    other.registered_ = false;
  }
  return *this;
}

umx_err ZeroCopyWriter::Bind(const ZeroCopyRing &ring,
                             uint32_t source_id) noexcept {
  if (!ring.valid()) {
    return UMX_ERR_INVALID;
  }
  Close();
  ring_ = ring;
  source_id_ = source_id;
  writer_pid_ = detail::CurrentOsPid();
  cached_tail_gran_ =
      ring_.arena()->tail_granules.load(std::memory_order_acquire) & kGranuleMask;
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

void ZeroCopyWriter::Close() noexcept {
  if (registered_ && ring_.valid()) {
    ring_.hot()->active_pubs.fetch_sub(1u, std::memory_order_acq_rel);
  }
  registered_ = false;
  ring_ = ZeroCopyRing{};
}

bool ZeroCopyWriter::EvictOneOldestForSpace() noexcept {
  auto *arena = ring_.arena();
  const auto *contract = ring_.contract();
  auto *hot = ring_.hot();
  const uint32_t rel13 =
      arena->release_seq13.load(std::memory_order_acquire) & kProdSeqMask;
  const uint32_t prod13 =
      UnpackSeq13(arena->prod_state.load(std::memory_order_acquire));
  if (rel13 == prod13) {
    return false;
  }

  const uint32_t phys = rel13 & arena->desc_mask;
  auto *desc = reinterpret_cast<ZeroCopySlotDesc *>(ring_.DescPtr(phys));
  const uint32_t s = desc->slot_seq.load(std::memory_order_acquire);
  const uint32_t tag = desc->slot_tag.load(std::memory_order_acquire);

  if (tag == detail::MakeSlotTag(s, detail::kSlotDiscarded)) {
    return ring_.TryAdvanceRelease();
  }

  if (tag == detail::MakeSlotTag(s, detail::kSlotCommitted)) {
    // Respect any active strict consumer or RetentionPolicy::kAtLeastOneConsumed.
    if (contract->retention_policy ==
        static_cast<uint8_t>(RetentionPolicy::kAtLeastOneConsumed)) {
      ring_.AdvanceConsumedSeq();
    }
    const uint32_t cur_write =
        hot->write_seq.load(std::memory_order_acquire) & detail::kSeqMask;
    uint32_t min_floor = cur_write;
    bool has_floor = detail::ComputeBackpressureFloor(
        contract, hot, ring_.ConsumerTable(), contract->consumer_table_slots,
        cur_write, &min_floor);
    if (has_floor && !detail::SeqAfter(min_floor, s)) {
      if (ring_.ReclaimStaleEndpoints() > 0u) {
        has_floor = detail::ComputeBackpressureFloor(
            contract, hot, ring_.ConsumerTable(), contract->consumer_table_slots,
            cur_write, &min_floor);
      }
      if (has_floor && !detail::SeqAfter(min_floor, s)) {
        return false;
      }
    }

    const uint32_t ls = desc->lease_state.load(std::memory_order_acquire);
    if ((ls & kLeaseReadersMask) != 0u) {
      // Oldest arena frame is pinned by an active SampleView; probe dead PIDs once.
      (void)ring_.ReclaimStaleEndpoints();
      if ((desc->lease_state.load(std::memory_order_acquire) &
           kLeaseReadersMask) != 0u) {
        return false;
      }
    }
    AdvanceSeqMonotonic(&arena->oldest_ring_seq, (s + 1u) & detail::kSeqMask);
    desc->lease_state.fetch_and(~kLeaseRingBit, std::memory_order_seq_cst);
    return ring_.TryAdvanceRelease();
  }

  return ring_.TryAdvanceRelease();
}

umx_err ZeroCopyWriter::LoanBytes(uint32_t size,
                                  ZeroCopyLoan *out_loan) noexcept {
  if (!valid() || !out_loan) {
    return UMX_ERR_INVALID;
  }
  out_loan->Discard();

  const auto *contract = ring_.contract();
  auto *hot = ring_.hot();
  auto *arena = ring_.arena();

  if (size > arena->max_payload_bytes) {
    return UMX_ERR_INVALID;
  }

  const bool is_overwrite =
      contract->overflow_policy ==
      static_cast<uint8_t>(OverflowPolicy::kOverwriteOldest);
  const bool is_at_least_one =
      contract->retention_policy ==
      static_cast<uint8_t>(RetentionPolicy::kAtLeastOneConsumed);
  const uint32_t gbytes = arena->granule_bytes;
  const uint32_t gshift = arena->granule_shift;
  const uint32_t req_granules =
      size == 0u ? 1u : static_cast<uint32_t>(AlignUp(size, gbytes) >> gshift);
  const uint32_t arena_gran_mask = arena->arena_granules - 1u;

  bool reclaimed_stale_rj = false;
  uint32_t spin_iter = 0u;
  uint32_t state = arena->prod_state.load(std::memory_order_acquire);

  for (;;) {
    const uint32_t seq13 = UnpackSeq13(state);
    const uint32_t head_gran = UnpackHeadGran(state);
    const uint32_t phys = seq13 & arena->desc_mask;
    auto *desc = reinterpret_cast<ZeroCopySlotDesc *>(ring_.DescPtr(phys));

    const uint32_t live_mask = hot->strict_mask.load(std::memory_order_acquire);
    const bool has_backpressure =
        !is_overwrite || is_at_least_one || (live_mask != 0u);

    // 1. Ensure descriptor slot is free (and strict/retention logical depth is available).
    const uint32_t tag = desc->slot_tag.load(std::memory_order_acquire);
    if (detail::SlotTagState(tag) != detail::kSlotEmpty) {
      (void)ring_.TryAdvanceRelease();
      if (detail::SlotTagState(desc->slot_tag.load(std::memory_order_acquire)) !=
          detail::kSlotEmpty) {
        if (is_overwrite && EvictOneOldestForSpace()) {
          state = arena->prod_state.load(std::memory_order_acquire);
          continue;
        }
        return has_backpressure ? UMX_ERR_FULL : UMX_ERR_BUSY;
      }
    }

    const uint32_t cur_seq30 = desc->slot_seq.load(std::memory_order_relaxed);
    if (has_backpressure) {
      const bool need_refresh =
          (live_mask != cached_strict_mask_) ||
          (detail::SeqDiff(cur_seq30, cached_min_seq_) >= contract->queue_depth);
      if (need_refresh) {
        (void)ring_.TryAdvanceRelease();
        uint32_t min_seq = cur_seq30;
        const bool has_floor = detail::ComputeBackpressureFloor(
            contract, hot, ring_.ConsumerTable(), contract->consumer_table_slots,
            cur_seq30, &min_seq, &cached_strict_mask_);
        cached_min_seq_ = min_seq;
        if (has_floor &&
            detail::SeqDiff(cur_seq30, cached_min_seq_) >=
                contract->queue_depth) {
          if (!reclaimed_stale_rj && ring_.ReclaimStaleEndpoints() > 0u) {
            reclaimed_stale_rj = true;
            state = arena->prod_state.load(std::memory_order_acquire);
            continue;
          }
          return UMX_ERR_FULL;
        }
      }
    }

    // 2. Compute contiguous arena claim (wrapping to offset 0 when tail < req_granules).
    const uint32_t off_gran = head_gran & arena_gran_mask;
    const uint32_t to_end_gran = arena->arena_granules - off_gran;
    const bool wraps = req_granules > to_end_gran;
    const uint32_t claimed_gran =
        wraps ? (to_end_gran + req_granules) : req_granules;
    const uint32_t payload_off_gran = wraps ? 0u : off_gran;

    uint32_t used_gran = (head_gran - cached_tail_gran_) & kGranuleMask;
    uint32_t free_gran =
        used_gran >= arena->arena_granules ? 0u : (arena->arena_granules - used_gran);

    if (free_gran < claimed_gran) {
      (void)ring_.TryAdvanceRelease();
      cached_tail_gran_ =
          arena->tail_granules.load(std::memory_order_acquire) & kGranuleMask;
      used_gran = (head_gran - cached_tail_gran_) & kGranuleMask;
      free_gran = used_gran >= arena->arena_granules
                      ? 0u
                      : (arena->arena_granules - used_gran);
    }

    while (free_gran < claimed_gran && is_overwrite) {
      if (!EvictOneOldestForSpace()) {
        break;
      }
      cached_tail_gran_ =
          arena->tail_granules.load(std::memory_order_acquire) & kGranuleMask;
      used_gran = (head_gran - cached_tail_gran_) & kGranuleMask;
      free_gran = used_gran >= arena->arena_granules
                      ? 0u
                      : (arena->arena_granules - used_gran);
    }

    if (free_gran < claimed_gran) {
      if (has_backpressure && !reclaimed_stale_rj &&
          ring_.ReclaimStaleEndpoints() > 0u) {
        reclaimed_stale_rj = true;
        cached_tail_gran_ =
            arena->tail_granules.load(std::memory_order_acquire) & kGranuleMask;
        state = arena->prod_state.load(std::memory_order_acquire);
        continue;
      }
      return has_backpressure ? UMX_ERR_FULL : UMX_ERR_BUSY;
    }

    // 3. Single 32-bit packed CAS claims BOTH descriptor and contiguous byte span!
    const uint32_t new_head_gran = (head_gran + claimed_gran) & kGranuleMask;
    const uint32_t next_seq13 = (seq13 + 1u) & kProdSeqMask;
    const uint32_t desired = PackProdState(new_head_gran, next_seq13);

    if (arena->prod_state.compare_exchange_weak(state, desired,
                                                std::memory_order_acq_rel,
                                                std::memory_order_acquire)) {
      const uint32_t seq30 = desc->slot_seq.load(std::memory_order_relaxed);
      const uint32_t byte_offset = payload_off_gran << gshift;
      const uint32_t byte_cap = req_granules << gshift;
      const uint64_t now_ns = pal::MonotonicTimeNs();

      desc->payload_offset.store(byte_offset, std::memory_order_relaxed);
      desc->capacity.store(byte_cap, std::memory_order_relaxed);
      desc->actual_len.store(0u, std::memory_order_relaxed);
      desc->claimed_granules.store(claimed_gran, std::memory_order_relaxed);
      desc->write_end_gran.store(new_head_gran, std::memory_order_relaxed);
      desc->writer_pid.store(writer_pid_, std::memory_order_relaxed);
      StoreDescEnvelope(desc, hot->epoch.load(std::memory_order_relaxed), now_ns,
                        now_ns, source_id_, 0u);
      desc->slot_tag.store(detail::MakeSlotTag(seq30, detail::kSlotWriting),
                           std::memory_order_release);

      AdvanceSeqMonotonic(&hot->write_seq, (seq30 + 1u) & detail::kSeqMask);

      out_loan->ring_ = ring_;
      out_loan->desc_ptr_ = reinterpret_cast<uint8_t *>(desc);
      out_loan->payload_ = ring_.ArenaBase() + byte_offset;
      out_loan->capacity_ = byte_cap;
      out_loan->seq_ = seq30;
      out_loan->next_seq13_ = next_seq13;
      out_loan->source_id_ = source_id_;
      return UMX_OK;
    }

    pal::SpinBackoffStep(spin_iter++);
  }
}

umx_err ZeroCopyWriter::Publish(const void *data, uint32_t size,
                                uint64_t stamp_ns, uint16_t flags) noexcept {
  if (!valid() || (size > 0u && !data)) {
    return UMX_ERR_INVALID;
  }
  ZeroCopyLoan loan;
  const umx_err err = LoanBytes(size, &loan);
  if (err != UMX_OK) {
    return err;
  }
  if (size > 0u) {
    ::memcpy(loan.data(), data, size);
  }
  return loan.Send(size, stamp_ns, flags);
}

// ============================================================================
// ZeroCopyReader
// ============================================================================

ZeroCopyReader::ZeroCopyReader(ZeroCopyReader &&other) noexcept
    : ring_(other.ring_),
      policy_(other.policy_),
      delivery_(other.delivery_),
      start_pos_(other.start_pos_),
      group_id_(other.group_id_),
      is_strict_(other.is_strict_),
      epoch_(other.epoch_),
      next_seq_(other.next_seq_),
      dropped_count_(other.dropped_count_),
      owner_id_(other.owner_id_),
      ep_slot_(other.ep_slot_),
      consumer_slot_(other.consumer_slot_),
      registered_(other.registered_),
      has_stall_timer_(other.has_stall_timer_),
      stalled_seq_(other.stalled_seq_),
      stall_since_ns_(other.stall_since_ns_) {
  other.ring_ = ZeroCopyRing{};
  other.ep_slot_ = -1;
  other.consumer_slot_ = -1;
  other.registered_ = false;
  other.has_stall_timer_ = false;
}

ZeroCopyReader &ZeroCopyReader::operator=(ZeroCopyReader &&other) noexcept {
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
    owner_id_ = other.owner_id_;
    ep_slot_ = other.ep_slot_;
    consumer_slot_ = other.consumer_slot_;
    registered_ = other.registered_;
    has_stall_timer_ = other.has_stall_timer_;
    stalled_seq_ = other.stalled_seq_;
    stall_since_ns_ = other.stall_since_ns_;
    other.ring_ = ZeroCopyRing{};
    other.ep_slot_ = -1;
    other.consumer_slot_ = -1;
    other.registered_ = false;
    other.has_stall_timer_ = false;
  }
  return *this;
}

uint32_t ZeroCopyReader::ComputeInitialCursor() const noexcept {
  const auto *hot = ring_.hot();
  const auto *contract = ring_.contract();
  const auto *arena = ring_.arena();

  const uint32_t cur_write =
      hot->write_seq.load(std::memory_order_acquire) & detail::kSeqMask;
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
    const uint32_t oldest =
        arena->oldest_ring_seq.load(std::memory_order_acquire) & detail::kSeqMask;
    const uint32_t span = detail::SeqDiff(cur_write, oldest);
    if (span > 0u && span <= contract->physical_slots) {
      return oldest;
    }
    return hot->latest_seq.load(std::memory_order_acquire) & detail::kSeqMask;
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

void ZeroCopyReader::SyncCursorForCurrentEpoch() noexcept {
  auto *hot = ring_.hot();
  epoch_ = hot->epoch.load(std::memory_order_acquire);
  has_stall_timer_ = false;
  next_seq_ = ComputeInitialCursor();
}

void ZeroCopyReader::PublishReaderCursor() noexcept {
  auto *hot = ring_.hot();
  if (group_id_ == 0u && consumer_slot_ >= 0) {
    ConsumerEntry *e = ring_.ConsumerTable() + consumer_slot_;
    e->claim_seq.store(next_seq_, std::memory_order_release);
    e->safe_seq.store(next_seq_, std::memory_order_release);
  }
  if (is_strict_) {
    AdvanceSeqMonotonic(&hot->floor_seq, next_seq_);
  }
  if (is_strict_ ||
      ring_.contract()->retention_policy ==
          static_cast<uint8_t>(RetentionPolicy::kAtLeastOneConsumed)) {
    (void)ring_.TryAdvanceRelease();
  }
}

umx_err ZeroCopyReader::Bind(const ZeroCopyRing &ring,
                             const SubscribeOptions &opts) noexcept {
  if (!ring.valid()) {
    return UMX_ERR_INVALID;
  }
  const bool eff_strict =
      detail::ResolveEffectiveStrict(ring.contract(), opts.delivery);
  if (eff_strict && opts.consume == ConsumePolicy::kLatest) {
    return UMX_ERR_INVALID;
  }

  Close();

  ZeroCopyRing mut_ring = ring;
  (void)mut_ring.ReclaimStaleEndpoints();

  ring_ = ring;
  policy_ = opts.consume;
  delivery_ = opts.delivery;
  start_pos_ = opts.start_pos;
  group_id_ = opts.group_id;
  is_strict_ = eff_strict;
  dropped_count_ = 0u;
  owner_id_ = (opts.owner_id != 0u) ? opts.owner_id : detail::CurrentOsPid();
  SyncCursorForCurrentEpoch();

  auto *hot = ring_.hot();
  auto *arena = ring_.arena();
  const auto *contract = ring_.contract();

  // 1. Claim HeldTable endpoint slot.
  int claimed_ep = -1;
  for (uint32_t e = 0; e < arena->held_slots; ++e) {
    auto *ep = reinterpret_cast<HeldEndpointSlot *>(ring_.HeldPtr(e));
    uint32_t expected = kEpFree;
    if (ep->state.compare_exchange_strong(expected, kEpBusy,
                                          std::memory_order_acq_rel,
                                          std::memory_order_acquire)) {
      ep->owner_id.store(owner_id_, std::memory_order_relaxed);
      ep->cursor_bit.store(kNoCursorBit, std::memory_order_relaxed);
      for (size_t k = 0; k < kMaxHeldViewsPerSubscriber; ++k) {
        ep->held[k].store(0u, std::memory_order_relaxed);
      }
      claimed_ep = static_cast<int>(e);
      break;
    }
  }
  if (claimed_ep < 0) {
    ring_ = ZeroCopyRing{};
    return UMX_ERR_BUSY;
  }
  ep_slot_ = static_cast<int8_t>(claimed_ep);

  // 2. Claim ConsumerTable slot if strict or competing consumer group.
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
        is_strict_, next_seq_, anchor_current, epoch_, owner_id_,
        /*dec_stale_active_subs=*/false, &consumer_slot_, &created_new);
    if (rc != UMX_OK) {
      auto *ep = reinterpret_cast<HeldEndpointSlot *>(
          ring_.HeldPtr(static_cast<uint32_t>(ep_slot_)));
      ep->owner_id.store(0u, std::memory_order_relaxed);
      ep->state.store(kEpFree, std::memory_order_release);
      ep_slot_ = -1;
      consumer_slot_ = -1;
      ring_ = ZeroCopyRing{};
      return rc;
    }
    const ConsumerEntry *ce = ring_.ConsumerTable() + consumer_slot_;
    next_seq_ = ce->claim_seq.load(std::memory_order_acquire) & detail::kSeqMask;
  }

  auto *ep = reinterpret_cast<HeldEndpointSlot *>(
      ring_.HeldPtr(static_cast<uint32_t>(ep_slot_)));
  ep->cursor_bit.store(
      consumer_slot_ >= 0 ? static_cast<uint32_t>(consumer_slot_) : kNoCursorBit,
      std::memory_order_relaxed);
  ep->state.store(kEpBound, std::memory_order_release);

  hot->active_subs.fetch_add(1u, std::memory_order_acq_rel);
  registered_ = true;
  return UMX_OK;
}

void ZeroCopyReader::Close() noexcept {
  if (registered_ && ring_.valid()) {
    auto *hot = ring_.hot();
    const bool was_strict = is_strict_;
    if (ep_slot_ >= 0) {
      auto *ep = reinterpret_cast<HeldEndpointSlot *>(
          ring_.HeldPtr(static_cast<uint32_t>(ep_slot_)));
      uint32_t exp = kEpBound;
      if (ep->state.compare_exchange_strong(exp, kEpBusy,
                                            std::memory_order_acq_rel,
                                            std::memory_order_acquire)) {
        if (consumer_slot_ >= 0) {
          detail::ConsumerTableUnbind(hot, ring_.ConsumerTable(),
                                      ring_.contract()->consumer_table_slots,
                                      consumer_slot_, owner_id_);
        }
        detail::SubClampedAtomic(&hot->active_subs, 1u);
        ep->cursor_bit.store(kNoCursorBit, std::memory_order_relaxed);

        if (EndpointHasAnyHeldViews(ep)) {
          ep->state.store(kEpDetachedWithViews, std::memory_order_release);
        } else {
          ep->owner_id.store(0u, std::memory_order_relaxed);
          ep->state.store(kEpFree, std::memory_order_release);
        }
      }
      ep_slot_ = -1;
    }
    consumer_slot_ = -1;
    if (was_strict ||
        ring_.contract()->overflow_policy ==
            static_cast<uint8_t>(OverflowPolicy::kRejectNew)) {
      (void)ring_.TryAdvanceRelease();
    }
  }
  registered_ = false;
  has_stall_timer_ = false;
  is_strict_ = false;
  group_id_ = 0u;
  ring_ = ZeroCopyRing{};
}

bool ZeroCopyReader::HasData() const noexcept {
  if (!valid()) return false;
  const auto *contract = ring_.contract();
  const auto *hot = ring_.hot();
  const auto *arena = ring_.arena();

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
    if (!detail::SeqAfter(after_latest, cursor_seq)) {
      return false;
    }
    const uint32_t phys = latest & arena->desc_mask;
    const auto *desc =
        reinterpret_cast<const ZeroCopySlotDesc *>(ring_.DescPtr(phys));
    return desc->slot_tag.load(std::memory_order_acquire) ==
               detail::MakeSlotTag(latest, detail::kSlotCommitted) &&
           (desc->lease_state.load(std::memory_order_acquire) & kLeaseRingBit) !=
               0u;
  }

  const uint32_t cur_write =
      hot->write_seq.load(std::memory_order_acquire) & detail::kSeqMask;
  const uint32_t avail = detail::SeqDiff(cur_write, cursor_seq);
  if (avail == 0u || avail >= detail::kSeqHalf) {
    return false;
  }

  uint32_t start_seq = cursor_seq;
  const uint32_t oldest_live =
      arena->oldest_ring_seq.load(std::memory_order_acquire) & detail::kSeqMask;
  if (!is_strict_ && detail::SeqAfter(oldest_live, start_seq)) {
    start_seq = oldest_live;
  }

  const uint32_t span = detail::SeqDiff(cur_write, start_seq);
  const uint32_t limit = span > 256u ? 256u : span;
  for (uint32_t i = 0; i < limit; ++i) {
    const uint32_t s = (start_seq + i) & detail::kSeqMask;
    const uint32_t phys = s & arena->desc_mask;
    const auto *desc =
        reinterpret_cast<const ZeroCopySlotDesc *>(ring_.DescPtr(phys));
    const uint32_t tag = desc->slot_tag.load(std::memory_order_acquire);
    if (tag == detail::MakeSlotTag(s, detail::kSlotCommitted) &&
        (desc->lease_state.load(std::memory_order_acquire) & kLeaseRingBit) !=
            0u) {
      return true;
    }
    if (tag == detail::MakeSlotTag(s, detail::kSlotDiscarded)) {
      continue;
    }
    const uint32_t slot_s =
        desc->slot_seq.load(std::memory_order_acquire) & detail::kSeqMask;
    if (detail::SeqAfter(slot_s, s)) {
      continue;
    }
    break;
  }
  return false;
}

umx_err ZeroCopyReader::TryTakeViewGrouped(SampleView *out_view) noexcept {
  const auto *contract = ring_.contract();
  auto *hot = ring_.hot();
  auto *arena = ring_.arena();
  ConsumerEntry *entry = ring_.ConsumerTable() + consumer_slot_;

  const uint32_t live_epoch = hot->epoch.load(std::memory_order_acquire);
  if (UMX_UNLIKELY(live_epoch != epoch_)) {
    epoch_ = live_epoch;
    has_stall_timer_ = false;
    const uint32_t reset_seq = ComputeInitialCursor();
    detail::ConsumerSyncGroupEpoch(hot, entry, live_epoch, reset_seq, owner_id_);
  }

  if (hot->published_count.load(std::memory_order_acquire) == 0u) {
    return UMX_ERR_EMPTY;
  }

  auto *ep = reinterpret_cast<HeldEndpointSlot *>(
      ring_.HeldPtr(static_cast<uint32_t>(ep_slot_)));
  int free_held_idx = -1;
  for (size_t k = 0; k < kMaxHeldViewsPerSubscriber; ++k) {
    if (ep->held[k].load(std::memory_order_relaxed) == 0u) {
      free_held_idx = static_cast<int>(k);
      break;
    }
  }
  if (free_held_idx < 0) {
    return UMX_ERR_BUSY;
  }

  auto try_lease_slot = [&](uint32_t target_seq, ZeroCopySlotDesc *desc,
                            uint32_t *out_gen16, umx_err *hard_err) -> bool {
    *hard_err = UMX_OK;
    uint32_t ls = desc->lease_state.load(std::memory_order_acquire);
    for (;;) {
      if ((ls & kLeaseRingBit) == 0u) {
        return false;
      }
      if ((ls & kLeaseReadersMask) == kLeaseReadersMask) {
        *hard_err = UMX_ERR_BUSY;
        return false;
      }
      if (desc->lease_state.compare_exchange_weak(
              ls, ls + 1u, std::memory_order_acq_rel,
              std::memory_order_acquire)) {
        break;
      }
    }

    const uint32_t confirm_tag = desc->slot_tag.load(std::memory_order_acquire);
    const uint32_t off = desc->payload_offset.load(std::memory_order_relaxed);
    const uint32_t cap = desc->capacity.load(std::memory_order_relaxed);
    const uint32_t len = desc->actual_len.load(std::memory_order_relaxed);

    if (confirm_tag != detail::MakeSlotTag(target_seq, detail::kSlotCommitted)) {
      desc->lease_state.fetch_sub(1u, std::memory_order_acq_rel);
      (void)ring_.TryAdvanceRelease();
      return false;
    }
    if (cap == 0u || cap > arena->arena_bytes || off > arena->arena_bytes - cap ||
        len > cap) {
      desc->lease_state.fetch_sub(1u, std::memory_order_acq_rel);
      (void)ring_.TryAdvanceRelease();
      *hard_err = UMX_ERR_CORRUPTED;
      return false;
    }

    *out_gen16 = (ls >> 16u) & 0xFFFFu;
    return true;
  };

  umx_err result = UMX_ERR_EMPTY;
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
          result = UMX_ERR_EMPTY;
          break;
        }
        const uint32_t phys = latest & arena->desc_mask;
        auto *desc = reinterpret_cast<ZeroCopySlotDesc *>(ring_.DescPtr(phys));
        if (desc->slot_tag.load(std::memory_order_acquire) !=
            detail::MakeSlotTag(latest, detail::kSlotCommitted)) {
          pal::SpinBackoffStep(retry);
          continue;
        }
        if (!entry->claim_seq.compare_exchange_weak(
                cur_claim, after_latest, std::memory_order_acq_rel,
                std::memory_order_acquire)) {
          continue;
        }
        uint32_t gen16 = 0u;
        umx_err hard_err = UMX_OK;
        if (!try_lease_slot(latest, desc, &gen16, &hard_err)) {
          if (hard_err != UMX_OK) {
            result = hard_err;
            break;
          }
          pal::SpinBackoffStep(retry);
          continue;
        }
        const uint32_t off = desc->payload_offset.load(std::memory_order_relaxed);
        const uint32_t len = desc->actual_len.load(std::memory_order_relaxed);
        const uint32_t tok = MakeHeldToken(gen16, phys);
        ep->held[free_held_idx].store(tok, std::memory_order_release);

        LoadDescEnvelope(desc, latest, len, &out_view->meta_);
        out_view->ring_ = ring_;
        out_view->desc_ptr_ = reinterpret_cast<uint8_t *>(desc);
        out_view->data_ = ring_.ArenaBase() + off;
        out_view->held_token_ = tok;
        out_view->ep_slot_ = ep_slot_;
        out_view->held_idx_ = static_cast<int8_t>(free_held_idx);

        desc->flags.fetch_or(kDescConsumedBit, std::memory_order_release);
        const uint32_t skipped = detail::SeqDiff(latest, cur_claim);
        if (skipped > 0u && skipped < detail::kSeqHalf) {
          dropped_count_ += skipped;
        }
        next_seq_ = after_latest;
        result = UMX_OK;
        break;
      }
    } else {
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

        if (!is_strict_) {
          const uint32_t oldest_live =
              arena->oldest_ring_seq.load(std::memory_order_acquire) &
              detail::kSeqMask;
          if (detail::SeqAfter(oldest_live, desired)) {
            if (entry->claim_seq.compare_exchange_weak(
                    desired, oldest_live, std::memory_order_acq_rel,
                    std::memory_order_acquire)) {
              dropped_count_ += detail::SeqDiff(oldest_live, desired);
            }
            has_stall_timer_ = false;
            continue;
          }
        }

        const uint32_t phys = desired & arena->desc_mask;
        auto *desc = reinterpret_cast<ZeroCopySlotDesc *>(ring_.DescPtr(phys));
        const uint32_t expected_committed =
            detail::MakeSlotTag(desired, detail::kSlotCommitted);
        const uint32_t expected_discarded =
            detail::MakeSlotTag(desired, detail::kSlotDiscarded);

        uint32_t tag = desc->slot_tag.load(std::memory_order_acquire);
        if (tag == expected_discarded) {
          (void)entry->claim_seq.compare_exchange_weak(
              desired, (desired + 1u) & detail::kSeqMask,
              std::memory_order_acq_rel, std::memory_order_acquire);
          has_stall_timer_ = false;
          continue;
        }

        if (tag != expected_committed) {
          if (!is_strict_) {
            const uint32_t oldest_live =
                arena->oldest_ring_seq.load(std::memory_order_acquire) &
                detail::kSeqMask;
            if (detail::SeqAfter(oldest_live, desired)) {
              continue;
            }
          }

          const uint32_t slot_s =
              desc->slot_seq.load(std::memory_order_acquire) & detail::kSeqMask;
          if (detail::SeqAfter(slot_s, desired)) {
            if (!is_strict_) {
              const uint32_t oldest_live =
                  arena->oldest_ring_seq.load(std::memory_order_acquire) &
                  detail::kSeqMask;
              if (detail::SeqAfter(oldest_live, desired)) {
                continue;
              }
            }
            (void)entry->claim_seq.compare_exchange_weak(
                desired, (desired + 1u) & detail::kSeqMask,
                std::memory_order_acq_rel, std::memory_order_acquire);
            has_stall_timer_ = false;
            continue;
          }

          const uint32_t fresh_write =
              hot->write_seq.load(std::memory_order_acquire) & detail::kSeqMask;
          if (detail::SeqDiff(fresh_write, desired) <= 1u) {
            result = UMX_ERR_EMPTY;
            break;
          }

          bool became_ready = false;
          for (uint32_t spin = 0u; spin < 16u; ++spin) {
            pal::SpinBackoffStep(spin);
            tag = desc->slot_tag.load(std::memory_order_acquire);
            if (tag == expected_committed || tag == expected_discarded) {
              became_ready = true;
              break;
            }
          }
          if (!became_ready) {
            if (tag == detail::MakeSlotTag(desired, detail::kSlotWriting)) {
              const uint32_t wpid =
                  desc->writer_pid.load(std::memory_order_acquire);
              if (wpid == 0u || wpid == owner_id_ ||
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
            uint32_t exp_writing =
                detail::MakeSlotTag(desired, detail::kSlotWriting);
            (void)desc->slot_tag.compare_exchange_strong(
                exp_writing, expected_discarded, std::memory_order_acq_rel,
                std::memory_order_acquire);
            if (entry->claim_seq.compare_exchange_weak(
                    desired, (desired + 1u) & detail::kSeqMask,
                    std::memory_order_acq_rel, std::memory_order_acquire)) {
              ++dropped_count_;
            }
            has_stall_timer_ = false;
            continue;
          }
          if (tag == expected_discarded) {
            (void)entry->claim_seq.compare_exchange_weak(
                desired, (desired + 1u) & detail::kSeqMask,
                std::memory_order_acq_rel, std::memory_order_acquire);
            has_stall_timer_ = false;
            continue;
          }
        }

        // Compete atomically to claim `desired` within this consumer group.
        const uint32_t next_s = (desired + 1u) & detail::kSeqMask;
        if (!entry->claim_seq.compare_exchange_weak(
                desired, next_s, std::memory_order_acq_rel,
                std::memory_order_acquire)) {
          continue;
        }

        uint32_t gen16 = 0u;
        umx_err hard_err = UMX_OK;
        if (!try_lease_slot(desired, desc, &gen16, &hard_err)) {
          if (hard_err != UMX_OK) {
            result = hard_err;
            break;
          }
          ++dropped_count_;
          continue;
        }

        const uint32_t off = desc->payload_offset.load(std::memory_order_relaxed);
        const uint32_t len = desc->actual_len.load(std::memory_order_relaxed);
        const uint32_t tok = MakeHeldToken(gen16, phys);
        ep->held[free_held_idx].store(tok, std::memory_order_release);

        LoadDescEnvelope(desc, desired, len, &out_view->meta_);
        out_view->ring_ = ring_;
        out_view->desc_ptr_ = reinterpret_cast<uint8_t *>(desc);
        out_view->data_ = ring_.ArenaBase() + off;
        out_view->held_token_ = tok;
        out_view->ep_slot_ = ep_slot_;
        out_view->held_idx_ = static_cast<int8_t>(free_held_idx);

        desc->flags.fetch_or(kDescConsumedBit, std::memory_order_release);
        next_seq_ = next_s;
        has_stall_timer_ = false;
        result = UMX_OK;
        break;
      }
    }
  }  // ConsumerInflightGuard exits BEFORE TryAdvanceRelease so safe_seq is up-to-date!

  if (result == UMX_OK) {
    if (is_strict_) {
      AdvanceSeqMonotonic(&hot->floor_seq,
                          entry->safe_seq.load(std::memory_order_acquire));
    }
    if (contract->retention_policy ==
        static_cast<uint8_t>(RetentionPolicy::kAtLeastOneConsumed)) {
      ring_.AdvanceConsumedSeq();
    }
    if (is_strict_ ||
        contract->retention_policy ==
            static_cast<uint8_t>(RetentionPolicy::kAtLeastOneConsumed)) {
      (void)ring_.TryAdvanceRelease();
    }
  }
  return result;
}

umx_err ZeroCopyReader::TryTakeView(SampleView *out_view) noexcept {
  if (!valid() || !out_view) {
    return UMX_ERR_INVALID;
  }
  out_view->Release();

  if (group_id_ != 0u && consumer_slot_ >= 0) {
    return TryTakeViewGrouped(out_view);
  }

  auto *hot = ring_.hot();
  auto *arena = ring_.arena();

  if (UMX_UNLIKELY(hot->epoch.load(std::memory_order_acquire) != epoch_)) {
    const uint64_t saved_drops = dropped_count_;
    const ZeroCopyRing saved_ring = ring_;
    SubscribeOptions saved_opts{};
    saved_opts.consume = policy_;
    saved_opts.delivery = delivery_;
    saved_opts.start_pos = start_pos_;
    saved_opts.group_id = group_id_;
    saved_opts.owner_id = owner_id_;
    registered_ = false;
    ep_slot_ = -1;
    consumer_slot_ = -1;
    const umx_err rebind_err = Bind(saved_ring, saved_opts);
    dropped_count_ = saved_drops;
    if (rebind_err != UMX_OK) {
      return rebind_err;
    }
  }

  if (hot->published_count.load(std::memory_order_acquire) == 0u) {
    return UMX_ERR_EMPTY;
  }

  // Locate a free HeldTable slot upfront so we never exceed kMaxHeldViewsPerSubscriber.
  auto *ep = reinterpret_cast<HeldEndpointSlot *>(
      ring_.HeldPtr(static_cast<uint32_t>(ep_slot_)));
  int free_held_idx = -1;
  for (size_t k = 0; k < kMaxHeldViewsPerSubscriber; ++k) {
    if (ep->held[k].load(std::memory_order_relaxed) == 0u) {
      free_held_idx = static_cast<int>(k);
      break;
    }
  }
  if (free_held_idx < 0) {
    return UMX_ERR_BUSY;
  }

  auto try_lease_slot = [&](uint32_t target_seq, ZeroCopySlotDesc *desc,
                            uint32_t *out_gen16, umx_err *hard_err) -> bool {
    *hard_err = UMX_OK;
    uint32_t ls = desc->lease_state.load(std::memory_order_acquire);
    for (;;) {
      if ((ls & kLeaseRingBit) == 0u) {
        return false;
      }
      if ((ls & kLeaseReadersMask) == kLeaseReadersMask) {
        *hard_err = UMX_ERR_BUSY;
        return false;
      }
      if (desc->lease_state.compare_exchange_weak(
              ls, ls + 1u, std::memory_order_acq_rel,
              std::memory_order_acquire)) {
        break;
      }
    }

    // Verify descriptor still belongs to target_seq and passes zero-trust bounds!
    const uint32_t confirm_tag = desc->slot_tag.load(std::memory_order_acquire);
    const uint32_t off = desc->payload_offset.load(std::memory_order_relaxed);
    const uint32_t cap = desc->capacity.load(std::memory_order_relaxed);
    const uint32_t len = desc->actual_len.load(std::memory_order_relaxed);

    if (confirm_tag != detail::MakeSlotTag(target_seq, detail::kSlotCommitted)) {
      desc->lease_state.fetch_sub(1u, std::memory_order_acq_rel);
      (void)ring_.TryAdvanceRelease();
      return false;
    }
    if (cap == 0u || cap > arena->arena_bytes || off > arena->arena_bytes - cap ||
        len > cap) {
      desc->lease_state.fetch_sub(1u, std::memory_order_acq_rel);
      (void)ring_.TryAdvanceRelease();
      *hard_err = UMX_ERR_CORRUPTED;
      return false;
    }

    *out_gen16 = (ls >> 16u) & 0xFFFFu;
    return true;
  };

  if (policy_ == ConsumePolicy::kLatest) {
    for (uint32_t retry = 0u; retry < 8u; ++retry) {
      const uint32_t latest =
          hot->latest_seq.load(std::memory_order_acquire) & detail::kSeqMask;
      const uint32_t after_latest = (latest + 1u) & detail::kSeqMask;
      if (!detail::SeqAfter(after_latest, next_seq_)) {
        return UMX_ERR_EMPTY;
      }

      const uint32_t phys = latest & arena->desc_mask;
      auto *desc = reinterpret_cast<ZeroCopySlotDesc *>(ring_.DescPtr(phys));
      if (desc->slot_tag.load(std::memory_order_acquire) !=
          detail::MakeSlotTag(latest, detail::kSlotCommitted)) {
        pal::SpinBackoffStep(retry);
        continue;
      }

      uint32_t gen16 = 0u;
      umx_err hard_err = UMX_OK;
      if (!try_lease_slot(latest, desc, &gen16, &hard_err)) {
        if (hard_err != UMX_OK) return hard_err;
        pal::SpinBackoffStep(retry);
        continue;
      }

      const uint32_t off = desc->payload_offset.load(std::memory_order_relaxed);
      const uint32_t len = desc->actual_len.load(std::memory_order_relaxed);
      const uint32_t tok = MakeHeldToken(gen16, phys);
      ep->held[free_held_idx].store(tok, std::memory_order_release);

      LoadDescEnvelope(desc, latest, len, &out_view->meta_);
      out_view->ring_ = ring_;
      out_view->desc_ptr_ = reinterpret_cast<uint8_t *>(desc);
      out_view->data_ = ring_.ArenaBase() + off;
      out_view->held_token_ = tok;
      out_view->ep_slot_ = ep_slot_;
      out_view->held_idx_ = static_cast<int8_t>(free_held_idx);

      desc->flags.fetch_or(kDescConsumedBit, std::memory_order_release);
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

    if (!is_strict_) {
      const uint32_t oldest_live =
          arena->oldest_ring_seq.load(std::memory_order_acquire) &
          detail::kSeqMask;
      if (detail::SeqAfter(oldest_live, next_seq_)) {
        dropped_count_ += detail::SeqDiff(oldest_live, next_seq_);
        next_seq_ = oldest_live;
        has_stall_timer_ = false;
        continue;
      }
    }

    const uint32_t desired = next_seq_;
    const uint32_t phys = desired & arena->desc_mask;
    auto *desc = reinterpret_cast<ZeroCopySlotDesc *>(ring_.DescPtr(phys));
    const uint32_t expected_committed =
        detail::MakeSlotTag(desired, detail::kSlotCommitted);
    const uint32_t expected_discarded =
        detail::MakeSlotTag(desired, detail::kSlotDiscarded);

    uint32_t tag = desc->slot_tag.load(std::memory_order_acquire);
    if (tag == expected_discarded) {
      next_seq_ = (desired + 1u) & detail::kSeqMask;
      has_stall_timer_ = false;
      PublishReaderCursor();
      continue;
    }

    if (tag != expected_committed) {
      if (!is_strict_) {
        const uint32_t oldest_live =
            arena->oldest_ring_seq.load(std::memory_order_acquire) &
            detail::kSeqMask;
        if (detail::SeqAfter(oldest_live, desired)) {
          continue;
        }
      }

      // Check if `desired` was discarded and immediately recycled by
      // TryAdvanceRelease() before this reader observed kSlotDiscarded.
      const uint32_t slot_s =
          desc->slot_seq.load(std::memory_order_acquire) & detail::kSeqMask;
      if (detail::SeqAfter(slot_s, desired)) {
        if (!is_strict_) {
          const uint32_t oldest_live =
              arena->oldest_ring_seq.load(std::memory_order_acquire) &
              detail::kSeqMask;
          if (detail::SeqAfter(oldest_live, desired)) {
            continue;
          }
        }
        next_seq_ = (desired + 1u) & detail::kSeqMask;
        has_stall_timer_ = false;
        PublishReaderCursor();
        continue;
      }

      const uint32_t fresh_write =
          hot->write_seq.load(std::memory_order_acquire) & detail::kSeqMask;
      if (detail::SeqDiff(fresh_write, desired) <= 1u) {
        return UMX_ERR_EMPTY;
      }

      bool became_ready = false;
      for (uint32_t spin = 0u; spin < 16u; ++spin) {
        pal::SpinBackoffStep(spin);
        tag = desc->slot_tag.load(std::memory_order_acquire);
        if (tag == expected_committed || tag == expected_discarded) {
          became_ready = true;
          break;
        }
      }
      if (!became_ready) {
        if (tag == detail::MakeSlotTag(desired, detail::kSlotWriting)) {
          const uint32_t wpid = desc->writer_pid.load(std::memory_order_acquire);
          if (wpid == 0u || wpid == owner_id_ || !detail::IsOsProcessDead(wpid)) {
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

        // Skip SIGKILLed cross-process writer slot and mark discarded.
        uint32_t exp_writing = detail::MakeSlotTag(desired, detail::kSlotWriting);
        (void)desc->slot_tag.compare_exchange_strong(
            exp_writing, expected_discarded, std::memory_order_acq_rel,
            std::memory_order_acquire);
        ++dropped_count_;
        next_seq_ = (desired + 1u) & detail::kSeqMask;
        has_stall_timer_ = false;
        PublishReaderCursor();
        (void)ring_.TryAdvanceRelease();
        continue;
      }
      if (tag == expected_discarded) {
        next_seq_ = (desired + 1u) & detail::kSeqMask;
        has_stall_timer_ = false;
        PublishReaderCursor();
        continue;
      }
    }

    uint32_t gen16 = 0u;
    umx_err hard_err = UMX_OK;
    if (!try_lease_slot(desired, desc, &gen16, &hard_err)) {
      if (hard_err != UMX_OK) return hard_err;
      // Evicted concurrently; advance if oldest_ring_seq didn't move past desired.
      const uint32_t oldest_live =
          arena->oldest_ring_seq.load(std::memory_order_acquire) &
          detail::kSeqMask;
      if (!detail::SeqAfter(oldest_live, desired)) {
        next_seq_ = (desired + 1u) & detail::kSeqMask;
        ++dropped_count_;
      }
      continue;
    }

    const uint32_t off = desc->payload_offset.load(std::memory_order_relaxed);
    const uint32_t len = desc->actual_len.load(std::memory_order_relaxed);
    const uint32_t tok = MakeHeldToken(gen16, phys);
    ep->held[free_held_idx].store(tok, std::memory_order_release);

    LoadDescEnvelope(desc, desired, len, &out_view->meta_);
    out_view->ring_ = ring_;
    out_view->desc_ptr_ = reinterpret_cast<uint8_t *>(desc);
    out_view->data_ = ring_.ArenaBase() + off;
    out_view->held_token_ = tok;
    out_view->ep_slot_ = ep_slot_;
    out_view->held_idx_ = static_cast<int8_t>(free_held_idx);

    desc->flags.fetch_or(kDescConsumedBit, std::memory_order_release);
    next_seq_ = (desired + 1u) & detail::kSeqMask;
    has_stall_timer_ = false;
    PublishReaderCursor();
    return UMX_OK;
  }
}

namespace {
bool ZeroCopyReaderHasDataThunk(void *ctx) {
  return static_cast<const ZeroCopyReader *>(ctx)->HasData();
}
}  // namespace

WaitChannelItem ZeroCopyReader::MakeWaitItem() const noexcept {
  WaitChannelItem item{};
  if (valid()) {
    item.hot = ring_.hot();
    item.pred = &ZeroCopyReaderHasDataThunk;
    item.ctx = const_cast<ZeroCopyReader *>(this);
    item.shared = (ring_.contract()->scope != UMX_SCOPE_PROCESS);
  }
  return item;
}

umx_err ZeroCopyReader::WaitForData(
    int64_t timeout_ns, const std::atomic<bool> *cancel) const noexcept {
  if (!valid()) {
    return UMX_ERR_INVALID;
  }
  WakeOptions opts{};
  opts.shared = (ring_.contract()->scope != UMX_SCOPE_PROCESS);
  return WaitChannelBell(ring_.hot(), &ZeroCopyReaderHasDataThunk,
                         const_cast<ZeroCopyReader *>(this), timeout_ns, opts,
                         cancel);
}

}  // namespace umx
