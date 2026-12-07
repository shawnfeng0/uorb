#include <umx_link/codec.h>

#include <string.h>

namespace umx {
namespace link {

namespace {

inline void PutU16LE(uint8_t *p, uint16_t v) noexcept {
  p[0] = static_cast<uint8_t>(v & 0xFFu);
  p[1] = static_cast<uint8_t>((v >> 8u) & 0xFFu);
}

inline void PutU32LE(uint8_t *p, uint32_t v) noexcept {
  p[0] = static_cast<uint8_t>(v & 0xFFu);
  p[1] = static_cast<uint8_t>((v >> 8u) & 0xFFu);
  p[2] = static_cast<uint8_t>((v >> 16u) & 0xFFu);
  p[3] = static_cast<uint8_t>((v >> 24u) & 0xFFu);
}

inline void PutU64LE(uint8_t *p, uint64_t v) noexcept {
  PutU32LE(p, static_cast<uint32_t>(v & 0xFFFFFFFFULL));
  PutU32LE(p + 4u, static_cast<uint32_t>((v >> 32u) & 0xFFFFFFFFULL));
}

inline uint16_t GetU16LE(const uint8_t *p) noexcept {
  return static_cast<uint16_t>(p[0]) |
         static_cast<uint16_t>(static_cast<uint16_t>(p[1]) << 8u);
}

inline uint32_t GetU32LE(const uint8_t *p) noexcept {
  return static_cast<uint32_t>(p[0]) |
         (static_cast<uint32_t>(p[1]) << 8u) |
         (static_cast<uint32_t>(p[2]) << 16u) |
         (static_cast<uint32_t>(p[3]) << 24u);
}

inline uint64_t GetU64LE(const uint8_t *p) noexcept {
  const uint64_t lo = static_cast<uint64_t>(GetU32LE(p));
  const uint64_t hi = static_cast<uint64_t>(GetU32LE(p + 4u));
  return lo | (hi << 32u);
}

// Compact 16-entry nibble lookup table for CRC-32C (Castagnoli 0x82F63B78).
// Uses only 64 bytes of Flash while running 4x faster than bit-by-bit!
constexpr uint32_t kCrc32cNibbleTable[16] = {
    0x00000000u, 0x105EC76Fu, 0x20BD8EDEu, 0x30E349B1u,
    0x417B1DBCu, 0x5125DAD3u, 0x61C69362u, 0x7198540Du,
    0x82F63B78u, 0x92A8FC17u, 0xA24BB5A6u, 0xB21572C9u,
    0xC38D26C4u, 0xD3D3E1ABu, 0xE330A81Au, 0xF36E6F75u,
};

}  // namespace

uint32_t Crc32c(const uint8_t *data, size_t len, uint32_t seed) noexcept {
  if (!data && len > 0u) return 0u;
  uint32_t crc = ~seed;
  for (size_t i = 0u; i < len; ++i) {
    crc ^= static_cast<uint32_t>(data[i]);
    crc = (crc >> 4u) ^ kCrc32cNibbleTable[crc & 0x0Fu];
    crc = (crc >> 4u) ^ kCrc32cNibbleTable[crc & 0x0Fu];
  }
  return ~crc;
}

size_t CobsEncode(const uint8_t *src, size_t src_len, uint8_t *dst,
                  size_t dst_cap) noexcept {
  if (!dst || dst_cap == 0u) return 0u;
  if (src_len > 0u && !src) return 0u;

  size_t read_idx = 0u;
  size_t write_idx = 1u;
  size_t code_idx = 0u;
  uint8_t code = 1u;

  while (read_idx < src_len) {
    if (src[read_idx] == 0u) {
      dst[code_idx] = code;
      code = 1u;
      if (write_idx >= dst_cap) return 0u;
      code_idx = write_idx++;
      ++read_idx;
    } else {
      if (write_idx >= dst_cap) return 0u;
      dst[write_idx++] = src[read_idx++];
      ++code;
      if (code == 0xFFu) {
        dst[code_idx] = code;
        code = 1u;
        if (read_idx < src_len) {
          if (write_idx >= dst_cap) return 0u;
          code_idx = write_idx++;
        } else {
          // Exact 254 non-zero bytes at end: no trailing code byte needed.
          return write_idx;
        }
      }
    }
  }
  dst[code_idx] = code;
  return write_idx;
}

size_t CobsDecode(const uint8_t *src, size_t src_len, uint8_t *dst,
                  size_t dst_cap) noexcept {
  if (!src || !dst || src_len == 0u) return 0u;

  size_t read_idx = 0u;
  size_t write_idx = 0u;

  while (read_idx < src_len) {
    const uint8_t code = src[read_idx];
    if (code == 0u) return 0u;  // Unexpected zero inside COBS block
    ++read_idx;

    const size_t copy_len = static_cast<size_t>(code) - 1u;
    if (read_idx + copy_len > src_len) return 0u;
    if (write_idx + copy_len > dst_cap) return 0u;

    for (size_t i = 0u; i < copy_len; ++i) {
      const uint8_t b = src[read_idx++];
      if (b == 0u) return 0u;  // Unexpected zero inside non-zero run
      dst[write_idx++] = b;
    }

    if (code < 0xFFu && read_idx < src_len) {
      if (write_idx >= dst_cap) return 0u;
      dst[write_idx++] = 0u;
    }
  }
  return write_idx;
}

size_t EncodeWireFrame(const LinkFrameHeader &hdr, const char *topic,
                       const uint8_t *payload, uint8_t *raw_scratch,
                       size_t raw_scratch_cap, uint8_t *wire_dst,
                       size_t wire_cap) noexcept {
  if (!raw_scratch || !wire_dst) return 0u;
  if (hdr.topic_len > kLinkMaxTopicLen) return 0u;
  if (hdr.topic_len > 0u && !topic) return 0u;
  if (hdr.payload_len > 0u && !payload) return 0u;

  const size_t body_len = kLinkHeaderBytes + static_cast<size_t>(hdr.topic_len) +
                          static_cast<size_t>(hdr.payload_len);
  const size_t raw_total = body_len + kLinkCrcBytes;
  if (raw_total > raw_scratch_cap) return 0u;

  raw_scratch[0] = hdr.version;
  raw_scratch[1] = static_cast<uint8_t>(hdr.frame_type);
  raw_scratch[2] = hdr.link_flags;
  raw_scratch[3] = static_cast<uint8_t>(hdr.encoding);
  PutU16LE(raw_scratch + 4u, hdr.sample_flags);
  PutU16LE(raw_scratch + 6u, hdr.topic_len);
  PutU32LE(raw_scratch + 8u, hdr.link_seq);
  PutU32LE(raw_scratch + 12u, hdr.type_hash);
  PutU32LE(raw_scratch + 16u, hdr.source_id);
  PutU32LE(raw_scratch + 20u, hdr.payload_len);
  PutU64LE(raw_scratch + 24u, hdr.stamp_ns);

  if (hdr.topic_len > 0u) {
    ::memcpy(raw_scratch + kLinkHeaderBytes, topic, hdr.topic_len);
  }
  if (hdr.payload_len > 0u) {
    ::memcpy(raw_scratch + kLinkHeaderBytes + hdr.topic_len, payload,
             hdr.payload_len);
  }

  const uint32_t crc = Crc32c(raw_scratch, body_len);
  PutU32LE(raw_scratch + body_len, crc);

  if (wire_cap < 3u) return 0u;
  wire_dst[0] = kFrameDelimiter;
  const size_t encoded =
      CobsEncode(raw_scratch, raw_total, wire_dst + 1u, wire_cap - 2u);
  if (encoded == 0u) return 0u;
  wire_dst[1u + encoded] = kFrameDelimiter;
  return encoded + 2u;
}

DecodeError DecodeWireFrame(const uint8_t *cobs_src, size_t cobs_len,
                            uint8_t *raw_dst, size_t raw_dst_cap,
                            DecodedFrame *out) noexcept {
  if (!cobs_src || !raw_dst || !out || cobs_len == 0u) {
    return DecodeError::kCobsError;
  }

  const size_t raw_len = CobsDecode(cobs_src, cobs_len, raw_dst, raw_dst_cap);
  if (raw_len == 0u) {
    return DecodeError::kCobsError;
  }
  if (raw_len < kLinkMinRawFrameBytes) {
    return DecodeError::kTooShort;
  }

  const size_t body_len = raw_len - kLinkCrcBytes;
  const uint32_t expected_crc = GetU32LE(raw_dst + body_len);
  const uint32_t actual_crc = Crc32c(raw_dst, body_len);
  if (actual_crc != expected_crc) {
    return DecodeError::kBadCrc;
  }

  if (raw_dst[0] != kLinkProtocolVersion) {
    return DecodeError::kBadVersion;
  }

  LinkFrameHeader hdr{};
  hdr.version = raw_dst[0];
  hdr.frame_type = static_cast<FrameType>(raw_dst[1]);
  hdr.link_flags = raw_dst[2];
  hdr.encoding = static_cast<Encoding>(raw_dst[3]);
  hdr.sample_flags = GetU16LE(raw_dst + 4u);
  hdr.topic_len = GetU16LE(raw_dst + 6u);
  hdr.link_seq = GetU32LE(raw_dst + 8u);
  hdr.type_hash = GetU32LE(raw_dst + 12u);
  hdr.source_id = GetU32LE(raw_dst + 16u);
  hdr.payload_len = GetU32LE(raw_dst + 20u);
  hdr.stamp_ns = GetU64LE(raw_dst + 24u);

  if (hdr.topic_len > kLinkMaxTopicLen) {
    return DecodeError::kLengthMismatch;
  }
  if (kLinkHeaderBytes + static_cast<size_t>(hdr.topic_len) +
          static_cast<size_t>(hdr.payload_len) !=
      body_len) {
    return DecodeError::kLengthMismatch;
  }

  out->header = hdr;
  out->topic = (hdr.topic_len > 0u)
                   ? reinterpret_cast<const char *>(raw_dst + kLinkHeaderBytes)
                   : nullptr;
  out->payload = (hdr.payload_len > 0u)
                     ? (raw_dst + kLinkHeaderBytes + hdr.topic_len)
                     : nullptr;
  return DecodeError::kOk;
}

}  // namespace link
}  // namespace umx
