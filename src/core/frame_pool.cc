#include <umx/frame_pool.h>

#include <new>
#include <string.h>

#include "core/consumer_table.h"

namespace umx {

namespace {

constexpr uint32_t kMinSlots = 2u;
constexpr uint32_t kMaxSeqRingSize = 1024u;
constexpr uint32_t kBaseFrameHeaders = sizeof(ChannelContractHeader) +
                                       sizeof(ChannelHotHeader) +
                                       sizeof(FramePoolHeader);

// FrameSlotDesc::lease_state layout (32-bit atomic):
//   bits 16..31 : gen16 (1..65535, wraps skipping 0)
//   bits 14..15 : state2 (0 = Free, 1 = Writing, 2 = Published)
//   bits  0..13 : active_readers (0..16383)
constexpr uint32_t kFrameReadersMask = 0x3FFFu;
constexpr uint32_t kFrameStateShift = 14u;
constexpr uint32_t kFrameStateMask = 0x3u;
constexpr uint32_t kFrameFree = 0u;
constexpr uint32_t kFrameWriting = 1u;
constexpr uint32_t kFramePublished = 2u;

// HeldEndpointSlot states
constexpr uint32_t kFpEpFree = 0u;
constexpr uint32_t kFpEpBound = 1u;
constexpr uint32_t kFpEpDetachedWithViews = 2u;
constexpr uint32_t kFpEpBusy = 3u;

struct alignas(64) FrameSlotDesc {
  std::atomic<uint32_t> lease_state;  // +0:  (gen16 << 16) | (state2 << 14) | readers14
  std::atomic<uint32_t> seq;          // +4:  30-bit publish seq
  std::atomic<uint32_t> epoch;        // +8:  channel epoch
  std::atomic<uint32_t> actual_len;   // +12: committed payload length <= frame_bytes
  std::atomic<uint32_t> pub_ns_lo;    // +16: published_ns low 32
  std::atomic<uint32_t> pub_ns_hi;    // +20: published_ns high 32
  std::atomic<uint32_t> stamp_ns_lo;  // +24: stamp_ns low 32
  std::atomic<uint32_t> stamp_ns_hi;  // +28: stamp_ns high 32
  std::atomic<uint32_t> source_id;    // +32: publisher source_id
  std::atomic<uint32_t> flags;        // +36: 16-bit sample flags
  std::atomic<uint32_t> writer_pid;   // +40: OS PID for SIGKILL recovery
  uint32_t reserved[5];               // +44..63
};

static_assert(sizeof(FrameSlotDesc) == 64,
              "FrameSlotDesc must be exactly 64 bytes");

struct alignas(8) FrameSeqEntry {
  std::atomic<uint32_t> seq_tag;      // +0: (seq30 << 1) | 1u once committed
  std::atomic<uint32_t> slot_packed;  // +4: (gen16 << 16) | slot_idx
};

static_assert(sizeof(FrameSeqEntry) == 8,
              "FrameSeqEntry must be exactly 8 bytes");

struct alignas(64) FrameHeldEndpoint {
  std::atomic<uint32_t> state;     // +0: kFpEpFree/Bound/DetachedWithViews/Busy
  std::atomic<uint32_t> owner_id;  // +4: OS PID or logical owner_id
  uint32_t reserved[2];            // +8..15
  // Entry: (gen16 << 16) | 0x8000u | (slot_idx & 0x7FFFu), 0 = empty
  std::atomic<uint32_t> held[kMaxHeldFramesPerSubscriber];  // +16..47
  uint8_t pad[16];                                          // +48..63
};

static_assert(sizeof(FrameHeldEndpoint) == 64,
              "FrameHeldEndpoint must be exactly 64 bytes");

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

inline uint32_t LeaseGen(uint32_t ls) noexcept { return (ls >> 16u) & 0xFFFFu; }
inline uint32_t LeaseState(uint32_t ls) noexcept {
  return (ls >> kFrameStateShift) & kFrameStateMask;
}
inline uint32_t LeaseReaders(uint32_t ls) noexcept {
  return ls & kFrameReadersMask;
}
inline uint32_t PackLease(uint32_t gen16, uint32_t st2,
                          uint32_t readers14) noexcept {
  return ((gen16 & 0xFFFFu) << 16u) | ((st2 & kFrameStateMask) << kFrameStateShift) |
         (readers14 & kFrameReadersMask);
}
inline uint32_t NextGen16(uint32_t ls) noexcept {
  const uint32_t n = (LeaseGen(ls) + 1u) & 0xFFFFu;
  return n == 0u ? 1u : n;
}
inline uint32_t MakeSeqTag(uint32_t seq30) noexcept {
  return ((seq30 & detail::kSeqMask) << 1u) | 1u;
}
inline uint32_t MakeHeldToken(uint32_t gen16, uint32_t slot_idx) noexcept {
  return ((gen16 & 0xFFFFu) << 16u) | 0x8000u | (slot_idx & 0x7FFFu);
}

struct ComputedFpLayout {
  uint32_t frame_bytes;
  uint32_t frame_stride;
  uint32_t slot_count;
  uint32_t seq_ring_size;
  uint32_t held_slots;
  uint32_t desc_offset;
  uint32_t seq_ring_offset;
  uint32_t held_offset;
  size_t pool_offset;
  size_t total_bytes;
};

bool ComputeFpGeometry(const FramePoolConfig &cfg,
                       ComputedFpLayout *out) noexcept {
  if (cfg.frame_bytes == 0u || cfg.frame_bytes > (256u * 1024u * 1024u)) {
    return false;
  }
  if (cfg.slot_count < kMinSlots || cfg.slot_count > kMaxFramePoolSlots) {
    return false;
  }
  if (!IsPowerOfTwo(cfg.payload_align) || cfg.payload_align < 8u ||
      cfg.payload_align > 128u) {
    return false;
  }
  if (cfg.max_subscribers == 0u ||
      cfg.max_subscribers > kMaxFramePoolSubscribers) {
    return false;
  }

  uint32_t seq_ring_size = RoundUpPow2(cfg.slot_count * 2u);
  if (seq_ring_size < 4u) seq_ring_size = 4u;
  if (seq_ring_size > kMaxSeqRingSize) seq_ring_size = kMaxSeqRingSize;

  const size_t frame_stride_sz = AlignUp(cfg.frame_bytes, cfg.payload_align);
  if (frame_stride_sz > UINT32_MAX) {
    return false;
  }
  const uint32_t frame_stride = static_cast<uint32_t>(frame_stride_sz);

  const uint32_t desc_offset = kBaseFrameHeaders;
  const size_t desc_bytes =
      static_cast<size_t>(cfg.slot_count) * sizeof(FrameSlotDesc);
  const size_t seq_ring_offset = AlignUp(desc_offset + desc_bytes, 64u);
  const size_t seq_ring_bytes =
      static_cast<size_t>(seq_ring_size) * sizeof(FrameSeqEntry);
  const size_t held_offset = AlignUp(seq_ring_offset + seq_ring_bytes, 64u);
  const size_t held_bytes =
      static_cast<size_t>(cfg.max_subscribers) * sizeof(FrameHeldEndpoint);
  const size_t pool_align =
      cfg.payload_align < 64u ? size_t{64} : static_cast<size_t>(cfg.payload_align);
  const size_t pool_offset = AlignUp(held_offset + held_bytes, pool_align);

  if (static_cast<size_t>(cfg.slot_count) >
      (SIZE_MAX - pool_offset) / frame_stride_sz) {
    return false;
  }
  const size_t total_bytes =
      pool_offset + static_cast<size_t>(cfg.slot_count) * frame_stride_sz;

  out->frame_bytes = cfg.frame_bytes;
  out->frame_stride = frame_stride;
  out->slot_count = cfg.slot_count;
  out->seq_ring_size = seq_ring_size;
  out->held_slots = cfg.max_subscribers;
  out->desc_offset = desc_offset;
  out->seq_ring_offset = static_cast<uint32_t>(seq_ring_offset);
  out->held_offset = static_cast<uint32_t>(held_offset);
  out->pool_offset = pool_offset;
  out->total_bytes = total_bytes;
  return true;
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

void StoreFrameEnvelope(FrameSlotDesc *desc, uint32_t epoch, uint64_t pub_ns,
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

void LoadFrameEnvelope(const FrameSlotDesc *desc, uint32_t seq,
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

void DecrementFrameReaderForGen(FrameSlotDesc *desc,
                                uint32_t expected_gen16) noexcept {
  uint32_t ls = desc->lease_state.load(std::memory_order_acquire);
  for (;;) {
    if (LeaseGen(ls) != expected_gen16 || LeaseReaders(ls) == 0u) {
      return;
    }
    if (desc->lease_state.compare_exchange_weak(ls, ls - 1u,
                                                std::memory_order_acq_rel,
                                                std::memory_order_acquire)) {
      return;
    }
  }
}

bool EndpointHasHeldFrames(const FrameHeldEndpoint *ep) noexcept {
  for (size_t k = 0; k < kMaxHeldFramesPerSubscriber; ++k) {
    if (ep->held[k].load(std::memory_order_acquire) != 0u) {
      return true;
    }
  }
  return false;
}

}  // namespace

// ============================================================================
// FramePool
// ============================================================================

uint8_t *FramePool::DescPtr(uint32_t slot_idx) const noexcept {
  return base_ + contract_->ring_offset +
         static_cast<size_t>(slot_idx) * sizeof(FrameSlotDesc);
}

uint8_t *FramePool::SeqEntryPtr(uint32_t ring_idx) const noexcept {
  return base_ + pool_->seq_ring_offset +
         static_cast<size_t>(ring_idx) * sizeof(FrameSeqEntry);
}

uint8_t *FramePool::HeldPtr(uint32_t ep_idx) const noexcept {
  return base_ + pool_->held_offset +
         static_cast<size_t>(ep_idx) * sizeof(FrameHeldEndpoint);
}

size_t FramePool::RequiredBytes(const FramePoolConfig &cfg) noexcept {
  ComputedFpLayout lay{};
  if (!ComputeFpGeometry(cfg, &lay)) {
    return 0u;
  }
  return lay.total_bytes;
}

umx_err FramePool::Init(RegionView region, const FramePoolConfig &cfg,
                        bool was_abandoned) noexcept {
  if (!region.valid() ||
      (reinterpret_cast<uintptr_t>(region.data) & 63u) != 0u) {
    return UMX_ERR_INVALID;
  }

  ComputedFpLayout lay{};
  if (!ComputeFpGeometry(cfg, &lay)) {
    return UMX_ERR_INVALID;
  }
  if (region.size < lay.total_bytes) {
    return UMX_ERR_NO_MEM;
  }

  auto *contract = reinterpret_cast<ChannelContractHeader *>(region.data);
  auto *hot = reinterpret_cast<ChannelHotHeader *>(
      region.data + sizeof(ChannelContractHeader));
  auto *pool = reinterpret_cast<FramePoolHeader *>(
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
  contract->channel_mode = static_cast<uint8_t>(ChannelMode::kFramePool);
  contract->encoding = static_cast<uint8_t>(cfg.encoding);
  contract->scope = static_cast<uint8_t>(cfg.scope);
  contract->overflow_policy =
      static_cast<uint8_t>(OverflowPolicy::kOverwriteOldest);
  contract->durability = static_cast<uint8_t>(cfg.durability);
  contract->retention_policy = static_cast<uint8_t>(RetentionPolicy::kDefault);
  contract->type_hash = cfg.type_hash;
  contract->payload_size = lay.frame_bytes;
  contract->payload_align = cfg.payload_align;
  contract->queue_depth = lay.slot_count;
  contract->physical_slots = lay.slot_count;
  contract->slot_stride = sizeof(FrameSlotDesc);
  contract->slot_payload_off = 0u;
  contract->ring_offset = lay.desc_offset;
  contract->pool_offset = static_cast<uint64_t>(lay.pool_offset);
  contract->total_bytes = static_cast<uint64_t>(lay.total_bytes);
  contract->consumer_table_offset = 0u;
  contract->consumer_table_slots = 0u;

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

  ::memset(pool, 0, sizeof(FramePoolHeader));
  pool->frame_bytes = lay.frame_bytes;
  pool->frame_stride = lay.frame_stride;
  pool->slot_count = lay.slot_count;
  pool->seq_ring_size = lay.seq_ring_size;
  pool->seq_ring_mask = lay.seq_ring_size - 1u;
  pool->seq_ring_offset = lay.seq_ring_offset;
  pool->held_offset = lay.held_offset;
  pool->held_slots = lay.held_slots;

  for (uint32_t i = 0u; i < lay.slot_count; ++i) {
    uint8_t *p = region.data + lay.desc_offset +
                 static_cast<size_t>(i) * sizeof(FrameSlotDesc);
    auto *d = ::new (p) FrameSlotDesc{};
    d->lease_state.store(PackLease(1u, kFrameFree, 0u),
                         std::memory_order_relaxed);
    d->seq.store(0u, std::memory_order_relaxed);
    d->epoch.store(0u, std::memory_order_relaxed);
    d->actual_len.store(0u, std::memory_order_relaxed);
    d->pub_ns_lo.store(0u, std::memory_order_relaxed);
    d->pub_ns_hi.store(0u, std::memory_order_relaxed);
    d->stamp_ns_lo.store(0u, std::memory_order_relaxed);
    d->stamp_ns_hi.store(0u, std::memory_order_relaxed);
    d->source_id.store(0u, std::memory_order_relaxed);
    d->flags.store(0u, std::memory_order_relaxed);
    d->writer_pid.store(0u, std::memory_order_relaxed);
  }

  for (uint32_t i = 0u; i < lay.seq_ring_size; ++i) {
    uint8_t *p = region.data + lay.seq_ring_offset +
                 static_cast<size_t>(i) * sizeof(FrameSeqEntry);
    auto *e = ::new (p) FrameSeqEntry{};
    e->seq_tag.store(0u, std::memory_order_relaxed);
    e->slot_packed.store(0u, std::memory_order_relaxed);
  }

  for (uint32_t e = 0u; e < lay.held_slots; ++e) {
    uint8_t *p = region.data + lay.held_offset +
                 static_cast<size_t>(e) * sizeof(FrameHeldEndpoint);
    auto *ep = ::new (p) FrameHeldEndpoint{};
    ep->state.store(kFpEpFree, std::memory_order_relaxed);
    ep->owner_id.store(0u, std::memory_order_relaxed);
    for (size_t k = 0; k < kMaxHeldFramesPerSubscriber; ++k) {
      ep->held[k].store(0u, std::memory_order_relaxed);
    }
  }

  hot->ready_flag.store(1u, std::memory_order_release);

  base_ = region.data;
  size_ = region.size;
  contract_ = contract;
  hot_ = hot;
  pool_ = pool;
  return UMX_OK;
}

umx_err FramePool::Attach(RegionView region,
                          const FramePoolConfig &expected_cfg) noexcept {
  if (!region.valid() || region.size < kBaseFrameHeaders ||
      (reinterpret_cast<uintptr_t>(region.data) & 63u) != 0u) {
    return UMX_ERR_INVALID;
  }

  const auto *contract =
      reinterpret_cast<const ChannelContractHeader *>(region.data);
  auto *hot = reinterpret_cast<ChannelHotHeader *>(
      region.data + sizeof(ChannelContractHeader));
  auto *pool = reinterpret_cast<FramePoolHeader *>(
      region.data + sizeof(ChannelContractHeader) + sizeof(ChannelHotHeader));

  if (hot->ready_flag.load(std::memory_order_acquire) != 1u ||
      contract->magic != kChannelMagic) {
    return UMX_ERR_CORRUPTED;
  }
  if (contract->protocol_version != kChannelProtocolVersion) {
    return UMX_ERR_VERSION_MISMATCH;
  }
  if (contract->channel_mode != static_cast<uint8_t>(ChannelMode::kFramePool)) {
    return UMX_ERR_QOS_MISMATCH;
  }

  // Zero-trust bounds validation on all SHM geometry & offsets!
  if (pool->frame_bytes == 0u || pool->frame_stride < pool->frame_bytes ||
      pool->slot_count < kMinSlots || pool->slot_count > kMaxFramePoolSlots ||
      !IsPowerOfTwo(pool->seq_ring_size) || pool->seq_ring_size < 4u ||
      pool->seq_ring_size > kMaxSeqRingSize ||
      pool->seq_ring_mask != pool->seq_ring_size - 1u ||
      pool->held_slots == 0u || pool->held_slots > kMaxFramePoolSubscribers ||
      contract->ring_offset != kBaseFrameHeaders ||
      contract->physical_slots != pool->slot_count) {
    return UMX_ERR_CORRUPTED;
  }

  const uint64_t expected_seq_off = AlignUp(
      static_cast<size_t>(contract->ring_offset) +
          static_cast<size_t>(pool->slot_count) * sizeof(FrameSlotDesc),
      64u);
  const uint64_t expected_held_off = AlignUp(
      static_cast<size_t>(expected_seq_off) +
          static_cast<size_t>(pool->seq_ring_size) * sizeof(FrameSeqEntry),
      64u);
  const uint64_t held_end =
      expected_held_off +
      static_cast<uint64_t>(pool->held_slots) * sizeof(FrameHeldEndpoint);
  if (pool->seq_ring_offset != expected_seq_off ||
      pool->held_offset != expected_held_off ||
      contract->pool_offset < held_end ||
      (contract->pool_offset & 63u) != 0u) {
    return UMX_ERR_CORRUPTED;
  }

  const uint64_t min_total =
      contract->pool_offset +
      static_cast<uint64_t>(pool->slot_count) * pool->frame_stride;
  if (contract->total_bytes < min_total || region.size < contract->total_bytes) {
    return UMX_ERR_CORRUPTED;
  }

  if ((expected_cfg.type_hash != 0u &&
       contract->type_hash != expected_cfg.type_hash) ||
      (expected_cfg.frame_bytes != 0u &&
       pool->frame_bytes != expected_cfg.frame_bytes) ||
      contract->payload_align < expected_cfg.payload_align) {
    return UMX_ERR_TYPE_MISMATCH;
  }

  if (expected_cfg.slot_count != 0u &&
      (pool->slot_count != expected_cfg.slot_count ||
       contract->durability != static_cast<uint8_t>(expected_cfg.durability))) {
    return UMX_ERR_QOS_MISMATCH;
  }

  base_ = region.data;
  size_ = region.size;
  contract_ = contract;
  hot_ = hot;
  pool_ = pool;
  return UMX_OK;
}

uint32_t FramePool::ReclaimOwner(uint32_t dead_owner_id) noexcept {
  if (!valid() || dead_owner_id == 0u) return 0u;

  uint32_t reclaimed = 0u;
  for (uint32_t e = 0u; e < pool_->held_slots; ++e) {
    auto *ep = reinterpret_cast<FrameHeldEndpoint *>(HeldPtr(e));
    uint32_t st = ep->state.load(std::memory_order_acquire);
    if (st != kFpEpBound && st != kFpEpDetachedWithViews) {
      continue;
    }
    if (ep->owner_id.load(std::memory_order_acquire) != dead_owner_id) {
      continue;
    }
    if (!ep->state.compare_exchange_strong(st, kFpEpBusy,
                                           std::memory_order_acq_rel,
                                           std::memory_order_acquire)) {
      continue;
    }
    if (ep->owner_id.load(std::memory_order_relaxed) != dead_owner_id) {
      ep->state.store(st, std::memory_order_release);
      continue;
    }

    for (size_t k = 0; k < kMaxHeldFramesPerSubscriber; ++k) {
      const uint32_t tok = ep->held[k].exchange(0u, std::memory_order_acq_rel);
      if (tok != 0u) {
        const uint32_t gen16 = (tok >> 16u) & 0xFFFFu;
        const uint32_t slot_idx = tok & 0x7FFFu;
        if (slot_idx < pool_->slot_count) {
          auto *desc = reinterpret_cast<FrameSlotDesc *>(DescPtr(slot_idx));
          DecrementFrameReaderForGen(desc, gen16);
        }
      }
    }

    if (st == kFpEpBound) {
      detail::SubClampedAtomic(&hot_->active_subs, 1u);
    }
    ep->owner_id.store(0u, std::memory_order_relaxed);
    ep->state.store(kFpEpFree, std::memory_order_release);
    ++reclaimed;
  }

  // Also reclaim any slot left in kFrameWriting by this dead writer owner.
  for (uint32_t i = 0u; i < pool_->slot_count; ++i) {
    auto *desc = reinterpret_cast<FrameSlotDesc *>(DescPtr(i));
    uint32_t ls = desc->lease_state.load(std::memory_order_acquire);
    if (LeaseState(ls) == kFrameWriting &&
        desc->writer_pid.load(std::memory_order_acquire) == dead_owner_id) {
      const uint32_t freed = PackLease(NextGen16(ls), kFrameFree, 0u);
      if (desc->lease_state.compare_exchange_strong(
              ls, freed, std::memory_order_acq_rel, std::memory_order_acquire)) {
        ++reclaimed;
      }
    }
  }

  return reclaimed;
}

uint32_t FramePool::ReclaimStaleEndpoints() noexcept {
  if (!valid() ||
      contract_->scope == static_cast<uint8_t>(Scope::kProcess)) {
    return 0u;
  }
  uint32_t total = 0u;
  for (uint32_t e = 0u; e < pool_->held_slots; ++e) {
    const auto *ep = reinterpret_cast<const FrameHeldEndpoint *>(HeldPtr(e));
    const uint32_t st = ep->state.load(std::memory_order_acquire);
    if (st != kFpEpBound && st != kFpEpDetachedWithViews) continue;
    const uint32_t pid = ep->owner_id.load(std::memory_order_acquire);
    if (detail::IsOsProcessDead(pid)) {
      total += ReclaimOwner(pid);
    }
  }
  for (uint32_t i = 0u; i < pool_->slot_count; ++i) {
    const auto *desc = reinterpret_cast<const FrameSlotDesc *>(DescPtr(i));
    const uint32_t ls = desc->lease_state.load(std::memory_order_acquire);
    if (LeaseState(ls) == kFrameWriting) {
      const uint32_t pid = desc->writer_pid.load(std::memory_order_acquire);
      if (detail::IsOsProcessDead(pid)) {
        total += ReclaimOwner(pid);
      }
    }
  }
  return total;
}

// ============================================================================
// FramePoolLoan
// ============================================================================

FramePoolLoan::FramePoolLoan(FramePoolLoan &&other) noexcept
    : pool_(other.pool_),
      payload_(other.payload_),
      capacity_(other.capacity_),
      slot_idx_(other.slot_idx_),
      gen16_(other.gen16_),
      source_id_(other.source_id_) {
  other.pool_ = FramePool{};
  other.payload_ = nullptr;
  other.capacity_ = 0u;
}

FramePoolLoan &FramePoolLoan::operator=(FramePoolLoan &&other) noexcept {
  if (this != &other) {
    Discard();
    pool_ = other.pool_;
    payload_ = other.payload_;
    capacity_ = other.capacity_;
    slot_idx_ = other.slot_idx_;
    gen16_ = other.gen16_;
    source_id_ = other.source_id_;
    other.pool_ = FramePool{};
    other.payload_ = nullptr;
    other.capacity_ = 0u;
  }
  return *this;
}

umx_err FramePoolLoan::Send(uint32_t actual_len, uint64_t stamp_ns,
                            uint16_t flags) noexcept {
  if (!valid() || actual_len > capacity_) {
    return UMX_ERR_INVALID;
  }

  auto *hot = pool_.hot();
  auto *hdr = pool_.pool();
  const auto *contract = pool_.contract();
  auto *desc = reinterpret_cast<FrameSlotDesc *>(pool_.DescPtr(slot_idx_));

  const uint32_t seq =
      hot->write_seq.fetch_add(1u, std::memory_order_acq_rel) & detail::kSeqMask;
  const uint64_t now_ns = pal::MonotonicTimeNs();
  const uint64_t eff_stamp = (stamp_ns != 0u) ? stamp_ns : now_ns;
  const uint32_t epoch = hot->epoch.load(std::memory_order_relaxed);

  desc->seq.store(seq, std::memory_order_relaxed);
  desc->actual_len.store(actual_len, std::memory_order_relaxed);
  StoreFrameEnvelope(desc, epoch, now_ns, eff_stamp, source_id_, flags);

  // Publish slot state BEFORE making seq_ring entry visible!
  desc->lease_state.store(PackLease(gen16_, kFramePublished, 0u),
                          std::memory_order_release);

  auto *seq_entry = reinterpret_cast<FrameSeqEntry *>(
      pool_.SeqEntryPtr(seq & hdr->seq_ring_mask));
  seq_entry->slot_packed.store((gen16_ << 16u) | (slot_idx_ & 0xFFFFu),
                               std::memory_order_relaxed);
  seq_entry->seq_tag.store(MakeSeqTag(seq), std::memory_order_release);

  PublishLatestSeq(hot, seq);
  NotifyChannel(hot, contract->scope != UMX_SCOPE_PROCESS);

  pool_ = FramePool{};
  payload_ = nullptr;
  capacity_ = 0u;
  return UMX_OK;
}

void FramePoolLoan::Discard() noexcept {
  if (!valid()) return;
  auto *desc = reinterpret_cast<FrameSlotDesc *>(pool_.DescPtr(slot_idx_));
  const uint32_t next_gen = NextGen16(gen16_ << 16u);
  desc->lease_state.store(PackLease(next_gen, kFrameFree, 0u),
                          std::memory_order_release);
  pool_ = FramePool{};
  payload_ = nullptr;
  capacity_ = 0u;
}

// ============================================================================
// FramePoolView
// ============================================================================

FramePoolView::FramePoolView(FramePoolView &&other) noexcept
    : pool_(other.pool_),
      data_(other.data_),
      meta_(other.meta_),
      slot_idx_(other.slot_idx_),
      held_token_(other.held_token_),
      ep_slot_(other.ep_slot_),
      held_idx_(other.held_idx_) {
  other.pool_ = FramePool{};
  other.data_ = nullptr;
  other.held_token_ = 0u;
  other.ep_slot_ = -1;
  other.held_idx_ = -1;
}

FramePoolView &FramePoolView::operator=(FramePoolView &&other) noexcept {
  if (this != &other) {
    Release();
    pool_ = other.pool_;
    data_ = other.data_;
    meta_ = other.meta_;
    slot_idx_ = other.slot_idx_;
    held_token_ = other.held_token_;
    ep_slot_ = other.ep_slot_;
    held_idx_ = other.held_idx_;
    other.pool_ = FramePool{};
    other.data_ = nullptr;
    other.held_token_ = 0u;
    other.ep_slot_ = -1;
    other.held_idx_ = -1;
  }
  return *this;
}

void FramePoolView::Release() noexcept {
  if (!valid()) return;

  bool should_dec = true;
  if (ep_slot_ >= 0 && held_idx_ >= 0 && held_token_ != 0u) {
    auto *ep = reinterpret_cast<FrameHeldEndpoint *>(
        pool_.HeldPtr(static_cast<uint32_t>(ep_slot_)));
    uint32_t expected = held_token_;
    if (!ep->held[held_idx_].compare_exchange_strong(
            expected, 0u, std::memory_order_acq_rel,
            std::memory_order_acquire)) {
      should_dec = false;
    } else if (ep->state.load(std::memory_order_acquire) ==
               kFpEpDetachedWithViews) {
      if (!EndpointHasHeldFrames(ep)) {
        uint32_t exp_st = kFpEpDetachedWithViews;
        if (ep->state.compare_exchange_strong(exp_st, kFpEpBusy,
                                              std::memory_order_acq_rel,
                                              std::memory_order_acquire)) {
          if (!EndpointHasHeldFrames(ep)) {
            ep->owner_id.store(0u, std::memory_order_relaxed);
            ep->state.store(kFpEpFree, std::memory_order_release);
          } else {
            ep->state.store(kFpEpDetachedWithViews, std::memory_order_release);
          }
        }
      }
    }
  }

  if (should_dec) {
    auto *desc = reinterpret_cast<FrameSlotDesc *>(pool_.DescPtr(slot_idx_));
    desc->lease_state.fetch_sub(1u, std::memory_order_acq_rel);
  }

  pool_ = FramePool{};
  data_ = nullptr;
  held_token_ = 0u;
  ep_slot_ = -1;
  held_idx_ = -1;
}

// ============================================================================
// FramePoolWriter
// ============================================================================

FramePoolWriter::FramePoolWriter(FramePoolWriter &&other) noexcept
    : pool_(other.pool_),
      source_id_(other.source_id_),
      writer_pid_(other.writer_pid_),
      registered_(other.registered_) {
  other.pool_ = FramePool{};
  other.registered_ = false;
}

FramePoolWriter &FramePoolWriter::operator=(FramePoolWriter &&other) noexcept {
  if (this != &other) {
    Close();
    pool_ = other.pool_;
    source_id_ = other.source_id_;
    writer_pid_ = other.writer_pid_;
    registered_ = other.registered_;
    other.pool_ = FramePool{};
    other.registered_ = false;
  }
  return *this;
}

umx_err FramePoolWriter::Bind(const FramePool &pool,
                              uint32_t source_id) noexcept {
  if (!pool.valid()) return UMX_ERR_INVALID;
  Close();
  pool_ = pool;
  source_id_ = source_id;
  writer_pid_ = detail::CurrentOsPid();
  pool_.hot()->active_pubs.fetch_add(1u, std::memory_order_acq_rel);
  registered_ = true;
  return UMX_OK;
}

void FramePoolWriter::Close() noexcept {
  if (registered_ && pool_.valid()) {
    pool_.hot()->active_pubs.fetch_sub(1u, std::memory_order_acq_rel);
  }
  registered_ = false;
  pool_ = FramePool{};
}

umx_err FramePoolWriter::LoanFrame(FramePoolLoan *out_loan) noexcept {
  if (!valid() || !out_loan) return UMX_ERR_INVALID;
  out_loan->Discard();

  const auto *hdr = pool_.pool();
  const auto *hot = pool_.hot();
  const uint32_t nslots = hdr->slot_count;

  bool reclaimed = false;
  for (int attempt = 0; attempt < 6; ++attempt) {
    // Pass 1: claim any Free slot with 0 readers.
    for (uint32_t i = 0u; i < nslots; ++i) {
      auto *desc = reinterpret_cast<FrameSlotDesc *>(pool_.DescPtr(i));
      uint32_t ls = desc->lease_state.load(std::memory_order_acquire);
      if (LeaseState(ls) == kFrameFree && LeaseReaders(ls) == 0u) {
        const uint32_t next_gen = NextGen16(ls);
        if (desc->lease_state.compare_exchange_strong(
                ls, PackLease(next_gen, kFrameWriting, 0u),
                std::memory_order_acq_rel, std::memory_order_acquire)) {
          desc->writer_pid.store(writer_pid_, std::memory_order_relaxed);
          out_loan->pool_ = pool_;
          out_loan->payload_ = pool_.FrameDataPtr(i);
          out_loan->capacity_ = hdr->frame_bytes;
          out_loan->slot_idx_ = i;
          out_loan->gen16_ = next_gen;
          out_loan->source_id_ = source_id_;
          return UMX_OK;
        }
      }
    }

    // Pass 2: recycle the oldest unpinned Published slot (skipping ALL slots
    // pinned by slow readers, and preferring not to overwrite the newest frame!).
    const bool has_pub =
        hot->published_count.load(std::memory_order_acquire) > 0u;
    const uint32_t latest_seq =
        hot->latest_seq.load(std::memory_order_acquire) & detail::kSeqMask;
    const uint32_t cur_write =
        hot->write_seq.load(std::memory_order_acquire) & detail::kSeqMask;

    int best_non_latest = -1;
    uint32_t best_non_latest_lag = 0u;
    uint32_t best_non_latest_ls = 0u;

    int best_any = -1;
    uint32_t best_any_lag = 0u;
    uint32_t best_any_ls = 0u;

    for (uint32_t i = 0u; i < nslots; ++i) {
      const auto *desc =
          reinterpret_cast<const FrameSlotDesc *>(pool_.DescPtr(i));
      const uint32_t ls = desc->lease_state.load(std::memory_order_acquire);
      if (LeaseState(ls) != kFramePublished || LeaseReaders(ls) != 0u) {
        continue;
      }
      const uint32_t s = desc->seq.load(std::memory_order_acquire) & detail::kSeqMask;
      const uint32_t lag = detail::SeqDiff(cur_write, s);
      if (best_any < 0 || lag > best_any_lag) {
        best_any = static_cast<int>(i);
        best_any_lag = lag;
        best_any_ls = ls;
      }
      if (!has_pub || s != latest_seq) {
        if (best_non_latest < 0 || lag > best_non_latest_lag) {
          best_non_latest = static_cast<int>(i);
          best_non_latest_lag = lag;
          best_non_latest_ls = ls;
        }
      }
    }

    const int chosen = (best_non_latest >= 0) ? best_non_latest : best_any;
    if (chosen >= 0) {
      uint32_t expected_ls =
          (best_non_latest >= 0) ? best_non_latest_ls : best_any_ls;
      const uint32_t next_gen = NextGen16(expected_ls);
      auto *desc = reinterpret_cast<FrameSlotDesc *>(
          pool_.DescPtr(static_cast<uint32_t>(chosen)));
      if (desc->lease_state.compare_exchange_strong(
              expected_ls, PackLease(next_gen, kFrameWriting, 0u),
              std::memory_order_acq_rel, std::memory_order_acquire)) {
        desc->writer_pid.store(writer_pid_, std::memory_order_relaxed);
        out_loan->pool_ = pool_;
        out_loan->payload_ = pool_.FrameDataPtr(static_cast<uint32_t>(chosen));
        out_loan->capacity_ = hdr->frame_bytes;
        out_loan->slot_idx_ = static_cast<uint32_t>(chosen);
        out_loan->gen16_ = next_gen;
        out_loan->source_id_ = source_id_;
        return UMX_OK;
      }
      continue;
    }

    // Pass 3: all slots appear pinned or busy — probe dead SHM processes once.
    if (!reclaimed && pool_.ReclaimStaleEndpoints() > 0u) {
      reclaimed = true;
      continue;
    }
    break;
  }
  return UMX_ERR_BUSY;
}

umx_err FramePoolWriter::Publish(const void *data, uint32_t len,
                                 uint64_t stamp_ns, uint16_t flags) noexcept {
  if (!valid() || (len > 0u && !data) || len > pool_.FrameBytes()) {
    return UMX_ERR_INVALID;
  }
  FramePoolLoan loan;
  const umx_err rc = LoanFrame(&loan);
  if (rc != UMX_OK) return rc;
  if (len > 0u) {
    ::memcpy(loan.data(), data, len);
  }
  return loan.Send(len, stamp_ns, flags);
}

// ============================================================================
// FramePoolReader
// ============================================================================

FramePoolReader::FramePoolReader(FramePoolReader &&other) noexcept
    : pool_(other.pool_),
      policy_(other.policy_),
      epoch_(other.epoch_),
      next_seq_(other.next_seq_),
      dropped_count_(other.dropped_count_),
      owner_id_(other.owner_id_),
      ep_slot_(other.ep_slot_),
      registered_(other.registered_) {
  other.pool_ = FramePool{};
  other.ep_slot_ = -1;
  other.registered_ = false;
}

FramePoolReader &FramePoolReader::operator=(FramePoolReader &&other) noexcept {
  if (this != &other) {
    Close();
    pool_ = other.pool_;
    policy_ = other.policy_;
    epoch_ = other.epoch_;
    next_seq_ = other.next_seq_;
    dropped_count_ = other.dropped_count_;
    owner_id_ = other.owner_id_;
    ep_slot_ = other.ep_slot_;
    registered_ = other.registered_;
    other.pool_ = FramePool{};
    other.ep_slot_ = -1;
    other.registered_ = false;
  }
  return *this;
}

void FramePoolReader::SyncCursorForCurrentEpoch() noexcept {
  const auto *hot = pool_.hot();
  const auto *contract = pool_.contract();
  epoch_ = hot->epoch.load(std::memory_order_acquire);

  const uint32_t cur_write =
      hot->write_seq.load(std::memory_order_acquire) & detail::kSeqMask;
  const uint32_t pub_cnt = hot->published_count.load(std::memory_order_acquire);

  if (contract->durability ==
          static_cast<uint8_t>(Durability::kTransientLocal) &&
      pub_cnt > 0u) {
    next_seq_ =
        hot->latest_seq.load(std::memory_order_acquire) & detail::kSeqMask;
  } else {
    next_seq_ = cur_write;
  }
}

umx_err FramePoolReader::Bind(const FramePool &pool, ConsumePolicy policy,
                              uint32_t owner_id) noexcept {
  if (!pool.valid()) return UMX_ERR_INVALID;
  Close();

  FramePool mut_pool = pool;
  (void)mut_pool.ReclaimStaleEndpoints();

  pool_ = pool;
  policy_ = policy;
  dropped_count_ = 0u;
  owner_id_ = (owner_id != 0u) ? owner_id : detail::CurrentOsPid();
  SyncCursorForCurrentEpoch();

  const auto *hdr = pool_.pool();
  int claimed_ep = -1;
  for (uint32_t e = 0u; e < hdr->held_slots; ++e) {
    auto *ep = reinterpret_cast<FrameHeldEndpoint *>(pool_.HeldPtr(e));
    uint32_t expected = kFpEpFree;
    if (ep->state.compare_exchange_strong(expected, kFpEpBusy,
                                          std::memory_order_acq_rel,
                                          std::memory_order_acquire)) {
      ep->owner_id.store(owner_id_, std::memory_order_relaxed);
      for (size_t k = 0; k < kMaxHeldFramesPerSubscriber; ++k) {
        ep->held[k].store(0u, std::memory_order_relaxed);
      }
      ep->state.store(kFpEpBound, std::memory_order_release);
      claimed_ep = static_cast<int>(e);
      break;
    }
  }
  if (claimed_ep < 0) {
    pool_ = FramePool{};
    return UMX_ERR_BUSY;
  }
  ep_slot_ = static_cast<int8_t>(claimed_ep);
  pool_.hot()->active_subs.fetch_add(1u, std::memory_order_acq_rel);
  registered_ = true;
  return UMX_OK;
}

void FramePoolReader::Close() noexcept {
  if (registered_ && pool_.valid()) {
    if (ep_slot_ >= 0) {
      auto *ep = reinterpret_cast<FrameHeldEndpoint *>(
          pool_.HeldPtr(static_cast<uint32_t>(ep_slot_)));
      uint32_t exp = kFpEpBound;
      if (ep->state.compare_exchange_strong(exp, kFpEpBusy,
                                            std::memory_order_acq_rel,
                                            std::memory_order_acquire)) {
        detail::SubClampedAtomic(&pool_.hot()->active_subs, 1u);
        if (EndpointHasHeldFrames(ep)) {
          ep->state.store(kFpEpDetachedWithViews, std::memory_order_release);
        } else {
          ep->owner_id.store(0u, std::memory_order_relaxed);
          ep->state.store(kFpEpFree, std::memory_order_release);
        }
      }
      ep_slot_ = -1;
    }
  }
  registered_ = false;
  pool_ = FramePool{};
}

bool FramePoolReader::HasData() const noexcept {
  if (!valid()) return false;
  const auto *hot = pool_.hot();
  const auto *contract = pool_.contract();
  if (hot->epoch.load(std::memory_order_acquire) != epoch_) {
    return hot->published_count.load(std::memory_order_acquire) > 0u &&
           contract->durability ==
               static_cast<uint8_t>(Durability::kTransientLocal);
  }
  if (hot->published_count.load(std::memory_order_acquire) == 0u) {
    return false;
  }
  const uint32_t latest =
      hot->latest_seq.load(std::memory_order_acquire) & detail::kSeqMask;
  const uint32_t after_latest = (latest + 1u) & detail::kSeqMask;
  return detail::SeqAfter(after_latest, next_seq_);
}

umx_err FramePoolReader::TryTakeView(FramePoolView *out_view) noexcept {
  if (!valid() || !out_view) return UMX_ERR_INVALID;
  out_view->Release();

  const auto *hot = pool_.hot();
  const auto *hdr = pool_.pool();

  if (UMX_UNLIKELY(hot->epoch.load(std::memory_order_acquire) != epoch_)) {
    const uint64_t saved_drops = dropped_count_;
    const FramePool saved_pool = pool_;
    const ConsumePolicy saved_pol = policy_;
    const uint32_t saved_owner = owner_id_;
    registered_ = false;
    ep_slot_ = -1;
    const umx_err rc = Bind(saved_pool, saved_pol, saved_owner);
    dropped_count_ = saved_drops;
    if (rc != UMX_OK) return rc;
  }

  if (hot->published_count.load(std::memory_order_acquire) == 0u) {
    return UMX_ERR_EMPTY;
  }

  auto *ep = reinterpret_cast<FrameHeldEndpoint *>(
      pool_.HeldPtr(static_cast<uint32_t>(ep_slot_)));
  int free_held_idx = -1;
  for (size_t k = 0; k < kMaxHeldFramesPerSubscriber; ++k) {
    if (ep->held[k].load(std::memory_order_relaxed) == 0u) {
      free_held_idx = static_cast<int>(k);
      break;
    }
  }
  if (free_held_idx < 0) {
    return UMX_ERR_BUSY;
  }

  auto try_pin_seq = [&](uint32_t target_seq, uint32_t *out_slot,
                         uint32_t *out_gen16, uint32_t *out_len,
                         umx_err *hard_err) -> bool {
    *hard_err = UMX_OK;
    const auto *seq_entry = reinterpret_cast<const FrameSeqEntry *>(
        pool_.SeqEntryPtr(target_seq & hdr->seq_ring_mask));
    if (seq_entry->seq_tag.load(std::memory_order_acquire) !=
        MakeSeqTag(target_seq)) {
      return false;
    }
    const uint32_t packed =
        seq_entry->slot_packed.load(std::memory_order_acquire);
    const uint32_t gen16 = (packed >> 16u) & 0xFFFFu;
    const uint32_t slot_idx = packed & 0xFFFFu;
    if (slot_idx >= hdr->slot_count) {
      *hard_err = UMX_ERR_CORRUPTED;
      return false;
    }

    auto *desc = reinterpret_cast<FrameSlotDesc *>(pool_.DescPtr(slot_idx));
    uint32_t ls = desc->lease_state.load(std::memory_order_acquire);
    for (;;) {
      if (LeaseGen(ls) != gen16 || LeaseState(ls) != kFramePublished) {
        return false;
      }
      if (LeaseReaders(ls) == kFrameReadersMask) {
        *hard_err = UMX_ERR_BUSY;
        return false;
      }
      if (desc->lease_state.compare_exchange_weak(
              ls, ls + 1u, std::memory_order_acq_rel,
              std::memory_order_acquire)) {
        break;
      }
    }

    // Confirm slot still matches target_seq and passes zero-trust length bounds!
    const uint32_t actual_len = desc->actual_len.load(std::memory_order_relaxed);
    if ((desc->seq.load(std::memory_order_acquire) & detail::kSeqMask) !=
        target_seq) {
      desc->lease_state.fetch_sub(1u, std::memory_order_acq_rel);
      return false;
    }
    if (actual_len > hdr->frame_bytes) {
      desc->lease_state.fetch_sub(1u, std::memory_order_acq_rel);
      *hard_err = UMX_ERR_CORRUPTED;
      return false;
    }

    *out_slot = slot_idx;
    *out_gen16 = gen16;
    *out_len = actual_len;
    return true;
  };

  auto fill_view = [&](uint32_t target_seq, uint32_t slot_idx, uint32_t gen16,
                       uint32_t actual_len) {
    const uint32_t tok = MakeHeldToken(gen16, slot_idx);
    ep->held[free_held_idx].store(tok, std::memory_order_release);
    const auto *desc =
        reinterpret_cast<const FrameSlotDesc *>(pool_.DescPtr(slot_idx));
    LoadFrameEnvelope(desc, target_seq, actual_len, &out_view->meta_);
    out_view->pool_ = pool_;
    out_view->data_ = pool_.FrameDataPtr(slot_idx);
    out_view->slot_idx_ = slot_idx;
    out_view->held_token_ = tok;
    out_view->ep_slot_ = ep_slot_;
    out_view->held_idx_ = static_cast<int8_t>(free_held_idx);
  };

  if (policy_ == ConsumePolicy::kLatest) {
    for (uint32_t retry = 0u; retry < 8u; ++retry) {
      const uint32_t latest =
          hot->latest_seq.load(std::memory_order_acquire) & detail::kSeqMask;
      const uint32_t after_latest = (latest + 1u) & detail::kSeqMask;
      if (!detail::SeqAfter(after_latest, next_seq_)) {
        return UMX_ERR_EMPTY;
      }
      uint32_t slot_idx = 0u, gen16 = 0u, actual_len = 0u;
      umx_err hard_err = UMX_OK;
      if (!try_pin_seq(latest, &slot_idx, &gen16, &actual_len, &hard_err)) {
        if (hard_err != UMX_OK) return hard_err;
        pal::SpinBackoffStep(retry);
        continue;
      }
      fill_view(latest, slot_idx, gen16, actual_len);
      const uint32_t skipped = detail::SeqDiff(latest, next_seq_);
      if (skipped > 0u && skipped < detail::kSeqHalf) {
        dropped_count_ += skipped;
      }
      next_seq_ = after_latest;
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

    if (avail > hdr->seq_ring_size) {
      const uint32_t oldest = (cur_write - hdr->seq_ring_size) & detail::kSeqMask;
      dropped_count_ += detail::SeqDiff(oldest, next_seq_);
      next_seq_ = oldest;
    }

    const uint32_t desired = next_seq_;
    uint32_t slot_idx = 0u, gen16 = 0u, actual_len = 0u;
    umx_err hard_err = UMX_OK;
    if (try_pin_seq(desired, &slot_idx, &gen16, &actual_len, &hard_err)) {
      fill_view(desired, slot_idx, gen16, actual_len);
      next_seq_ = (desired + 1u) & detail::kSeqMask;
      return UMX_OK;
    }
    if (hard_err != UMX_OK) {
      return hard_err;
    }

    // Check whether desired hasn't finished committing yet vs was already recycled.
    const auto *seq_entry = reinterpret_cast<const FrameSeqEntry *>(
        pool_.SeqEntryPtr(desired & hdr->seq_ring_mask));
    const uint32_t st = seq_entry->seq_tag.load(std::memory_order_acquire);
    if (st == MakeSeqTag(desired)) {
      // Seq entry was committed, so try_pin_seq failed because the frame slot
      // was already recycled by a newer publish — count drop and advance!
      ++dropped_count_;
      next_seq_ = (desired + 1u) & detail::kSeqMask;
      continue;
    }
    const uint32_t fresh_write =
        hot->write_seq.load(std::memory_order_acquire) & detail::kSeqMask;
    if (detail::SeqDiff(fresh_write, desired) > hdr->seq_ring_size) {
      continue;  // Wrapped; outer loop will jump cleanly.
    }
    return UMX_ERR_EMPTY;
  }
}

namespace {
bool FramePoolReaderHasDataThunk(void *ctx) {
  return static_cast<const FramePoolReader *>(ctx)->HasData();
}
}  // namespace

WaitChannelItem FramePoolReader::MakeWaitItem() const noexcept {
  WaitChannelItem item{};
  if (valid()) {
    item.hot = pool_.hot();
    item.pred = &FramePoolReaderHasDataThunk;
    item.ctx = const_cast<FramePoolReader *>(this);
    item.shared = (pool_.contract()->scope != UMX_SCOPE_PROCESS);
  }
  return item;
}

umx_err FramePoolReader::WaitForData(
    int64_t timeout_ns, const std::atomic<bool> *cancel) const noexcept {
  if (!valid()) return UMX_ERR_INVALID;
  WakeOptions opts{};
  opts.shared = (pool_.contract()->scope != UMX_SCOPE_PROCESS);
  return WaitChannelBell(pool_.hot(), &FramePoolReaderHasDataThunk,
                         const_cast<FramePoolReader *>(this), timeout_ns, opts,
                         cancel);
}

}  // namespace umx
