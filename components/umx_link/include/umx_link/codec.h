/**
 * @file codec.h
 * Zero-OS, zero-heap wire framing codec for umx_link:
 *   - COBS (Consistent Overhead Byte Stuffing) with 0x00 frame delimiter
 *   - CRC-32C (Castagnoli) frame integrity check
 *   - Compact 32-byte explicit little-endian frame header
 *
 * Strictly C++14/C++17, -fno-exceptions -fno-rtti, zero STL, zero OS headers.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <umx/types.h>

namespace umx {
namespace link {

constexpr uint8_t kLinkProtocolVersion = 1u;
constexpr uint8_t kFrameDelimiter = 0x00u;
constexpr size_t kLinkHeaderBytes = 32u;
constexpr size_t kLinkCrcBytes = 4u;
constexpr size_t kLinkMinRawFrameBytes = kLinkHeaderBytes + kLinkCrcBytes;
constexpr size_t kLinkMaxTopicLen = 127u;

enum class FrameType : uint8_t {
  kData = 1u,
  kAck = 2u,
  kHeartbeat = 3u,
};

enum : uint8_t {
  kLinkFlagNone = 0u,
  kLinkFlagReliable = (1u << 0),  // Request ARQ ACK + dedup on this frame
};

/// Decoded wire header (host representation; serialized explicitly little-endian).
struct LinkFrameHeader {
  uint8_t version{kLinkProtocolVersion};
  FrameType frame_type{FrameType::kData};
  uint8_t link_flags{kLinkFlagNone};
  Encoding encoding{Encoding::kRawPod};
  uint16_t sample_flags{0u};
  uint16_t topic_len{0u};
  uint32_t link_seq{0u};
  uint32_t type_hash{0u};
  uint32_t source_id{0u};
  uint32_t payload_len{0u};
  uint64_t stamp_ns{0u};
};

/// Non-owning view into a decoded raw frame buffer.
struct DecodedFrame {
  LinkFrameHeader header{};
  const char *topic{nullptr};      // Not NUL-terminated; length is header.topic_len
  const uint8_t *payload{nullptr}; // Length is header.payload_len
};

/// Compute CRC-32C (Castagnoli, poly 0x82F63B78).
uint32_t Crc32c(const uint8_t *data, size_t len, uint32_t seed = 0u) noexcept;

/// Maximum COBS-encoded size (excluding trailing 0x00 delimiter).
inline constexpr size_t CobsMaxEncodedSize(size_t raw_len) noexcept {
  return raw_len + (raw_len / 254u) + 1u;
}

/// Encode `src[0..src_len)` with COBS into `dst[0..dst_cap)` (no 0x00 written).
/// Returns encoded byte count, or 0 on error (e.g. insufficient capacity).
size_t CobsEncode(const uint8_t *src, size_t src_len, uint8_t *dst,
                  size_t dst_cap) noexcept;

/// Decode COBS block `src[0..src_len)` (must not contain 0x00) into `dst`.
/// Returns decoded byte count on success, or 0 on malformed COBS / overflow.
size_t CobsDecode(const uint8_t *src, size_t src_len, uint8_t *dst,
                  size_t dst_cap) noexcept;

/// Maximum wire bytes needed for a complete delimited COBS frame
/// (`[0x00][COBS][0x00]` — leading 0x00 isolates each frame from prior UART noise).
inline constexpr size_t MaxWireFrameBytes(size_t topic_len,
                                          size_t payload_len) noexcept {
  return CobsMaxEncodedSize(kLinkHeaderBytes + topic_len + payload_len +
                            kLinkCrcBytes) +
         2u;  // leading + trailing 0x00 delimiters
}

/// Build and COBS-encode a complete wire frame (including trailing 0x00
/// delimiter) into `wire_dst[0..wire_cap)`.
/// `raw_scratch[0..raw_scratch_cap)` must hold at least
/// `kLinkHeaderBytes + topic_len + payload_len + kLinkCrcBytes`.
/// Returns total wire bytes written (including trailing 0x00), or 0 on error.
size_t EncodeWireFrame(const LinkFrameHeader &hdr, const char *topic,
                       const uint8_t *payload, uint8_t *raw_scratch,
                       size_t raw_scratch_cap, uint8_t *wire_dst,
                       size_t wire_cap) noexcept;

enum class DecodeError : uint8_t {
  kOk = 0,
  kCobsError = 1,
  kTooShort = 2,
  kBadVersion = 3,
  kBadCrc = 4,
  kLengthMismatch = 5,
};

/// COBS-decode and CRC-32C verify a single delimited block `cobs_src[0..cobs_len)`
/// (excluding the 0x00 delimiter) into `raw_dst[0..raw_dst_cap)`.
/// On `DecodeError::kOk`, `out->topic` and `out->payload` point into `raw_dst`.
DecodeError DecodeWireFrame(const uint8_t *cobs_src, size_t cobs_len,
                            uint8_t *raw_dst, size_t raw_dst_cap,
                            DecodedFrame *out) noexcept;

}  // namespace link
}  // namespace umx
