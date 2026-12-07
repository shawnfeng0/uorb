/**
 * @file scenario_04_video_stream.cc
 * Scenario 4 (REQ-SCENARIO-04): Variable-length H.264/H.265 video stream.
 *
 * Demonstrates:
 *  - ZeroCopyRing `LoanBytes(max_idr)` + `Send(actual_len, pts_ns, flags)` Shrink-on-Send
 *  - Large IDR keyframes (`UMX_FLAG_KEYFRAME`) + small P-frames + `UMX_FLAG_EOS`
 *  - Multi-subscriber zero-copy pointer sharing & late-joiner keyframe resync.
 */

#include <umx/node.h>
#include <umx/topic.h>

#include <cstdint>
#include <cstdio>
#include <cstring>

int main() {
  umx::NodeOptions opts{};
  opts.domain = "example_scen04_video";
  umx::Node node(opts);
  if (!node) return 1;

  umx::BytesTopicQos qos{};
  qos.arena_bytes = 64u * 1024u;
  qos.queue_depth = 32u;
  qos.max_subscribers = 4u;
  qos.overflow = umx::OverflowPolicy::kOverwriteOldest;
  qos.scope = umx::Scope::kProcess;

  umx::BytesTopic stream("/example/video/h264", qos);
  auto pub = node.AdvertiseBytes(stream);
  auto sub_rec = node.SubscribeBytes(stream, umx::ConsumePolicy::kSequential);
  auto sub_live = node.SubscribeBytes(stream, umx::ConsumePolicy::kSequential);
  if (!pub || !sub_rec || !sub_live) return 1;

  auto publish_nal = [&](uint32_t frame_id, uint32_t len, uint16_t flags) {
    // Always loan worst-case IDR capacity (24 KB), shrink on Send(len)!
    auto loan = pub.LoanBytes(24u * 1024u);
    if (!loan) return false;
    std::memcpy(loan.bytes(), &frame_id, sizeof(frame_id));
    std::memset(loan.bytes() + sizeof(frame_id), static_cast<int>(frame_id),
                len - sizeof(frame_id));
    return loan.Send(len, 33'333'333ULL * (frame_id + 1u), flags) == UMX_OK;
  };

  // GOP 1: IDR (18 KB) + 8 P-frames (1 KB each)
  if (!publish_nal(0u, 18u * 1024u, UMX_FLAG_KEYFRAME)) return 2;
  for (uint32_t i = 1u; i <= 8u; ++i) {
    if (!publish_nal(i, 1024u, 0u)) return 2;
  }

  // Late joiner attaches mid-GOP
  auto sub_late = node.SubscribeBytes(stream, umx::ConsumePolicy::kSequential);
  if (!sub_late) return 3;

  // Verify rec & live receive identical zero-copy pointers
  uint32_t shared_matches = 0u;
  for (uint32_t i = 0u; i <= 8u; ++i) {
    umx::BytesView v1, v2;
    if (sub_rec.TryTakeView(&v1) != UMX_OK ||
        sub_live.TryTakeView(&v2) != UMX_OK) {
      return 4;
    }
    if (v1.data() == v2.data()) ++shared_matches;
  }

  // Emit P-frame 9, GOP 2 IDR 10, P-frame 11, EOS 12
  publish_nal(9u, 900u, 0u);
  publish_nal(10u, 16u * 1024u, UMX_FLAG_KEYFRAME);
  publish_nal(11u, 800u, 0u);
  publish_nal(12u, 256u, UMX_FLAG_EOS);

  bool synced = false;
  uint32_t late_decoded = 0u;
  bool saw_eos = false;
  umx::BytesView vl;
  while (sub_late.TryTakeView(&vl) == UMX_OK) {
    if (!synced) {
      if ((vl.meta().flags & UMX_FLAG_KEYFRAME) == 0u) continue;
      synced = true;
    }
    ++late_decoded;
    if ((vl.meta().flags & UMX_FLAG_EOS) != 0u) {
      saw_eos = true;
      break;
    }
  }

  std::printf(
      "[Scenario 04] zero-copy shared=%u/9 | late_joiner resynced & decoded=%u frames (eos=%d)\n",
      shared_matches, late_decoded, saw_eos ? 1 : 0);
  return (shared_matches == 9u && late_decoded == 3u && saw_eos) ? 0 : 5;
}
