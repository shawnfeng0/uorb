/**
 * @file zero_copy_bytes.cc
 * Demonstrates UMX ZeroCopyRing contiguous zero-hole ByteArena:
 *   - Custom Codec<T> in-place encoding with Shrink-on-Send
 *   - 1-writer 2-reader true zero-copy BytesView sharing the exact same address
 */

#include <umx/node.h>
#include <umx/topic.h>

#include <cstdio>
#include <cstring>

struct PointBatch {
  uint32_t frame_id;
  uint32_t count;
  float xyz[16][3];
};

namespace umx {

template <>
struct Codec<PointBatch> {
  static constexpr Encoding kEncoding = Encoding::kUmxPod;
  static constexpr uint32_t kTypeHash = 0x10203040u;

  static size_t MaxEncodedSize(const PointBatch & /*b*/) noexcept {
    // Upper-bound reservation; Shrink-on-Send immediately returns unused tail!
    return 1024u;
  }

  static bool Encode(const PointBatch &b, void *dst, size_t cap,
                     uint32_t *out_len) noexcept {
    if (b.count > 16u) return false;
    const uint32_t bytes =
        static_cast<uint32_t>(8u + b.count * 3u * sizeof(float));
    if (cap < bytes) return false;
    auto *p = static_cast<uint8_t *>(dst);
    ::memcpy(p, &b.frame_id, 4u);
    ::memcpy(p + 4u, &b.count, 4u);
    if (b.count > 0u) {
      ::memcpy(p + 8u, b.xyz, b.count * 3u * sizeof(float));
    }
    *out_len = bytes;
    return true;
  }

  static bool Decode(const void *src, size_t len, PointBatch *out) noexcept {
    if (!src || !out || len < 8u) return false;
    const auto *p = static_cast<const uint8_t *>(src);
    ::memcpy(&out->frame_id, p, 4u);
    ::memcpy(&out->count, p + 4u, 4u);
    if (out->count > 16u || len != 8u + out->count * 3u * sizeof(float)) {
      return false;
    }
    if (out->count > 0u) {
      ::memcpy(out->xyz, p + 8u, out->count * 3u * sizeof(float));
    }
    return true;
  }
};

}  // namespace umx

int main() {
  umx::NodeOptions opts{};
  opts.domain = "example_zc";
  umx::Node node(opts);

  umx::BytesTopicQos qos{};
  qos.scope = umx::Scope::kProcess;
  qos.queue_depth = 8u;
  qos.arena_bytes = 8192u;
  qos.payload_align = 64u;
  qos.encoding = umx::Codec<PointBatch>::kEncoding;

  const umx::BytesTopic kLidar("/lidar/points", qos,
                               umx::Codec<PointBatch>::kTypeHash);
  auto pub = node.AdvertiseBytes(kLidar);
  auto sub1 = node.SubscribeBytes(kLidar);
  auto sub2 = node.SubscribeBytes(kLidar);
  if (!pub || !sub1 || !sub2) return 1;

  PointBatch batch{};
  batch.frame_id = 7u;
  batch.count = 2u;
  batch.xyz[0][0] = 1.5f;
  batch.xyz[1][2] = 4.25f;

  if (pub.PublishEncoded(batch, 123456ULL, UMX_FLAG_KEYFRAME) != UMX_OK) {
    return 1;
  }

  umx::BytesView v1, v2;
  if (sub1.TryTakeView(&v1) != UMX_OK || sub2.TryTakeView(&v2) != UMX_OK) {
    return 1;
  }

  PointBatch decoded{};
  if (!umx::Codec<PointBatch>::Decode(v1.data(), v1.size(), &decoded)) {
    return 1;
  }

  std::printf("Zero-copy shared pointer: %s (size=%u B, frame=%u, pt1.z=%.2f)\n",
              (v1.data() == v2.data()) ? "YES" : "NO", v1.size(),
              decoded.frame_id, static_cast<double>(decoded.xyz[1][2]));
  return 0;
}
