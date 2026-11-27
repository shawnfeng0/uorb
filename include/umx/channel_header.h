/**
 * @file channel_header.h
 * Shared binary layout for UMX channel headers (InlineRing & ZeroCopyRing).
 *
 * Strict cross-process & 32-bit MCU ABI guarantees:
 *   - All fields use fixed-width integers (no size_t, long, or bool)
 *   - Contract header (128B) and Hot header (128B) occupy separate cache lines
 *     (compatible with Apple Silicon 128B and x86/ARM 64B cache lines)
 *   - All hot atomic fields are 32-bit std::atomic<uint32_t> so ARMv7-M
 *     (Cortex-M3) and 32-bit RISC-V execute lock-free single instructions.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <atomic>

#include <umx/types.h>
#include <umx_pal/pal.h>

namespace umx {

constexpr uint32_t kChannelMagic = 0x43584D55u;  // "UMXC" little-endian
constexpr uint16_t kChannelProtocolVersion = 1u;
constexpr size_t kMaxRejectNewSubscribers = 8u;

enum class ChannelMode : uint8_t {
  kInline = 0,
  kZeroCopy = 1,
};

enum class ConsumePolicy : uint8_t {
  kSequential = 0, /**< In-order consumption; counts overrun drops */
  kLatest = 1,     /**< Always jump to most recently committed sample */
};

/// Metadata envelope delivered alongside every sample.
struct SampleMeta {
  uint32_t seq{0};
  uint32_t epoch{0};
  uint64_t published_ns{0};
  uint64_t stamp_ns{0};
  uint32_t source_id{0};
  uint32_t payload_len{0};
  uint16_t flags{0};
};

// ============================================================================
// Region 1: Immutable Contract Header (Offset 0, exactly 128 bytes)
// ============================================================================

struct alignas(128) ChannelContractHeader {
  uint32_t magic;             // +0:  kChannelMagic ("UMXC")
  uint16_t protocol_version;  // +4:  kChannelProtocolVersion
  uint16_t capability_flags;  // +6:  feature bitmask
  uint8_t channel_mode;       // +8:  ChannelMode
  uint8_t encoding;           // +9:  umx_encoding_t
  uint8_t scope;              // +10: umx_scope_t
  uint8_t overflow_policy;    // +11: umx_overflow_policy_t
  uint8_t durability;         // +12: umx_durability_t
  uint8_t reserved_u8[3];     // +13..15
  uint32_t type_hash;         // +16: wire type FNV-1a hash
  uint32_t payload_size;      // +20: fixed payload size (0 for variable ZeroCopy)
  uint32_t payload_align;     // +24: required payload alignment (power of 2)
  uint32_t queue_depth;       // +28: logical queue depth (power of 2)
  uint32_t physical_slots;    // +32: physical ring slots (power of 2)
  uint32_t slot_stride;       // +36: byte stride per ring slot
  uint32_t slot_payload_off;  // +40: byte offset from slot start to payload
  uint32_t ring_offset;       // +44: byte offset from region base to Slot 0
  uint64_t pool_offset;       // +48: byte offset to ChunkPool (0 for InlineRing)
  uint64_t total_bytes;       // +56: total region byte size
  uint8_t reserved_pad[64];   // +64..127: pad to 128B cache-line boundary
};

static_assert(sizeof(ChannelContractHeader) == 128,
              "ChannelContractHeader must be exactly 128 bytes");

// ============================================================================
// Region 2: Dynamic Hot Header (Offset 128, exactly 128 bytes, all 32-bit atomics)
// ============================================================================

struct alignas(128) ChannelHotHeader {
  std::atomic<uint32_t> ready_flag;       // +0:  1 once contract & ring are initialized
  std::atomic<uint32_t> epoch;            // +4:  incremented on abandoned SHM takeover
  std::atomic<uint32_t> write_seq;        // +8:  next sequence claimed by writers
  std::atomic<uint32_t> latest_seq;       // +12: most recently committed 30-bit seq
  std::atomic<uint32_t> published_count;  // +16: total committed publications (wraps)
  std::atomic<uint32_t> bell;             // +20: cross-process notification counter
  std::atomic<uint32_t> waiters;          // +24: parked waiter count (0 => zero-RMW fast path)
  std::atomic<uint32_t> active_pubs;      // +28: live publisher count
  std::atomic<uint32_t> active_subs;      // +32: live subscriber count
  std::atomic<uint32_t> floor_seq;        // +36: unconsumed floor when 0 subs on RejectNew
  std::atomic<uint32_t> sub_slot_mask;    // +40: bitmask of active RejectNew reader cursors
  std::atomic<uint32_t> sub_cursors[kMaxRejectNewSubscribers];  // +44..75: 8 x 4B cursors
  uint8_t reserved_pad[52];               // +76..127: pad to 128B cache-line boundary
};

static_assert(sizeof(ChannelHotHeader) == 128,
              "ChannelHotHeader must be exactly 128 bytes");
static_assert(sizeof(std::atomic<uint32_t>) == 4,
              "std::atomic<uint32_t> must be 4 bytes for cross-process ABI");

namespace detail {

// 30-bit sequence number space (0 .. 1,073,741,823) + 2-bit slot state tag.
constexpr uint32_t kSeqBits = 30u;
constexpr uint32_t kSeqMask = (1u << kSeqBits) - 1u;
constexpr uint32_t kSeqHalf = 1u << (kSeqBits - 1u);

constexpr uint32_t kSlotEmpty = 0u;
constexpr uint32_t kSlotWriting = 1u;
constexpr uint32_t kSlotCommitted = 2u;
constexpr uint32_t kSlotDiscarded = 3u;

inline constexpr uint32_t MakeSlotTag(uint32_t seq30, uint32_t state2) noexcept {
  return ((seq30 & kSeqMask) << 2u) | (state2 & 3u);
}

inline constexpr uint32_t SlotTagState(uint32_t tag) noexcept {
  return tag & 3u;
}

inline constexpr uint32_t SlotTagSeq(uint32_t tag) noexcept {
  return (tag >> 2u) & kSeqMask;
}

/// Unsigned modulo-2^30 difference (a - b).
inline constexpr uint32_t SeqDiff(uint32_t a, uint32_t b) noexcept {
  return (a - b) & kSeqMask;
}

/// True if `a` is strictly ahead of `b` in 30-bit circular sequence space.
inline constexpr bool SeqAfter(uint32_t a, uint32_t b) noexcept {
  return SeqDiff(a, b) > 0u && SeqDiff(a, b) < kSeqHalf;
}

}  // namespace detail

}  // namespace umx
