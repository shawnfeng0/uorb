#include <umx_link/bridge.h>

#include <new>
#include <string.h>

namespace umx {
namespace link {

namespace {

inline void CopyBounded(char *dst, size_t dst_cap, const char *src) noexcept {
  if (!dst || dst_cap == 0u) return;
  if (!src) {
    dst[0] = '\0';
    return;
  }
  const size_t n = ::strlen(src);
  const size_t copy = (n < dst_cap - 1u) ? n : (dst_cap - 1u);
  if (copy > 0u) ::memcpy(dst, src, copy);
  dst[copy] = '\0';
}

inline bool SeqDiffIsForward(uint32_t newer, uint32_t older) noexcept {
  const uint32_t diff = newer - older;
  return diff > 0u && diff < 0x80000000u;
}

}  // namespace

bool RemapTopicPath(const char *src_path, const char *from_prefix,
                    const char *to_prefix, char *out, size_t out_cap) noexcept {
  if (!src_path || !out || out_cap < 2u || src_path[0] != '/') return false;
  const char *fp = (from_prefix && from_prefix[0] != '\0') ? from_prefix : "/";
  const size_t fp_len = ::strlen(fp);
  const size_t src_len = ::strlen(src_path);

  // Prefix boundary match
  if (fp_len == 1u && fp[0] == '/') {
    // Matches any valid topic starting with '/'
  } else {
    if (src_len < fp_len || ::memcmp(src_path, fp, fp_len) != 0) return false;
    if (fp[fp_len - 1u] != '/' && src_path[fp_len] != '\0' &&
        src_path[fp_len] != '/') {
      return false;
    }
  }

  // Symmetric passthrough if to_prefix is empty or identical to from_prefix
  if (!to_prefix || to_prefix[0] == '\0' || ::strcmp(fp, to_prefix) == 0) {
    if (src_len + 1u > out_cap) return false;
    ::memcpy(out, src_path, src_len + 1u);
    return true;
  }

  // Compute suffix after matched prefix (strip leading '/' from suffix so we
  // can join cleanly without '//')
  const char *suffix = src_path + fp_len;
  while (*suffix == '/') ++suffix;
  const size_t suffix_len = ::strlen(suffix);

  size_t tp_len = ::strlen(to_prefix);
  while (tp_len > 1u && to_prefix[tp_len - 1u] == '/') --tp_len;

  size_t pos = 0u;
  if (tp_len == 1u && to_prefix[0] == '/') {
    if (1u + suffix_len + 1u > out_cap) return false;
    out[pos++] = '/';
    if (suffix_len > 0u) {
      ::memcpy(out + pos, suffix, suffix_len);
      pos += suffix_len;
    }
    out[pos] = '\0';
    return true;
  }

  const size_t need_slash = (suffix_len > 0u) ? 1u : 0u;
  if (tp_len + need_slash + suffix_len + 1u > out_cap) return false;
  ::memcpy(out, to_prefix, tp_len);
  pos = tp_len;
  if (need_slash) out[pos++] = '/';
  if (suffix_len > 0u) {
    ::memcpy(out + pos, suffix, suffix_len);
    pos += suffix_len;
  }
  out[pos] = '\0';
  return true;
}

umx_err Bridge::Init(Node &node, ByteTransport &transport,
                     const BridgeOptions &opts) noexcept {
  Close();
  if (!node.valid()) return UMX_ERR_INVALID;
  if (opts.max_frame_payload == 0u || opts.max_rules == 0u ||
      opts.max_endpoints == 0u || opts.tx_ring_bytes < 128u) {
    return UMX_ERR_INVALID;
  }

  node_ = &node;
  transport_ = &transport;
  opts_ = opts;
  stats_ = LinkStats{};

  raw_scratch_cap_ =
      kLinkHeaderBytes + kLinkMaxTopicLen + opts_.max_frame_payload + kLinkCrcBytes;
  wire_scratch_cap_ = CobsMaxEncodedSize(raw_scratch_cap_) + 2u;
  rx_cobs_cap_ = wire_scratch_cap_;
  sample_scratch_cap_ = opts_.max_frame_payload;

  // Ensure TX byte ring is power-of-2 and can hold at least one max wire frame.
  uint32_t min_tx = static_cast<uint32_t>(wire_scratch_cap_ + 64u);
  uint32_t req_tx = (opts_.tx_ring_bytes < min_tx) ? min_tx : opts_.tx_ring_bytes;
  uint32_t pow2_tx = 128u;
  while (pow2_tx < req_tx && pow2_tx < (1u << 29u)) {
    pow2_tx <<= 1u;
  }
  opts_.tx_ring_bytes = pow2_tx;

  tx_ring_storage_ = static_cast<uint8_t *>(pal::Alloc(opts_.tx_ring_bytes));
  rx_cobs_buf_ = static_cast<uint8_t *>(pal::Alloc(rx_cobs_cap_));
  raw_scratch_ = static_cast<uint8_t *>(pal::Alloc(raw_scratch_cap_));
  wire_scratch_ = static_cast<uint8_t *>(pal::Alloc(wire_scratch_cap_));
  sample_scratch_ = static_cast<uint8_t *>(pal::Alloc(sample_scratch_cap_));
  export_rules_ = static_cast<StoredExportRule *>(
      pal::Alloc(sizeof(StoredExportRule) * opts_.max_rules));
  import_rules_ = static_cast<StoredImportRule *>(
      pal::Alloc(sizeof(StoredImportRule) * opts_.max_rules));
  export_eps_ = static_cast<ExportEndpoint *>(
      pal::Alloc(sizeof(ExportEndpoint) * opts_.max_endpoints));
  import_eps_ = static_cast<ImportEndpoint *>(
      pal::Alloc(sizeof(ImportEndpoint) * opts_.max_endpoints));
  if (opts_.arq_window_size > 0u) {
    arq_slots_ = static_cast<ArqSlot *>(
        pal::Alloc(sizeof(ArqSlot) * opts_.arq_window_size));
  }

  if (!tx_ring_storage_ || !rx_cobs_buf_ || !raw_scratch_ || !wire_scratch_ ||
      !sample_scratch_ || !export_rules_ || !import_rules_ || !export_eps_ ||
      !import_eps_ || (opts_.arq_window_size > 0u && !arq_slots_)) {
    Close();
    return UMX_ERR_NO_MEM;
  }

  for (uint32_t i = 0u; i < opts_.max_endpoints; ++i) {
    ::new (&export_eps_[i]) ExportEndpoint();
    ::new (&import_eps_[i]) ImportEndpoint();
  }
  for (uint32_t i = 0u; i < opts_.arq_window_size; ++i) {
    ::new (&arq_slots_[i]) ArqSlot();
    arq_slots_[i].wire_buf =
        static_cast<uint8_t *>(pal::Alloc(wire_scratch_cap_));
    if (!arq_slots_[i].wire_buf) {
      Close();
      return UMX_ERR_NO_MEM;
    }
  }

  if (!tx_ring_.Init(tx_ring_storage_, opts_.tx_ring_bytes)) {
    Close();
    return UMX_ERR_INVALID;
  }
  rx_cobs_pos_ = 0u;
  rx_oversize_ = false;
  export_rule_count_ = 0u;
  import_rule_count_ = 0u;
  tx_be_seq_ = 0u;
  tx_rel_seq_ = 0u;
  rx_be_init_ = false;
  rx_be_expected_seq_ = 0u;
  rx_rel_init_ = false;
  rx_rel_high_seq_ = 0u;
  rx_rel_window_mask_ = 0u;
  last_discovery_ns_ = 0u;
  force_discovery_ = true;
  initialized_ = true;
  return UMX_OK;
}

void Bridge::Close() noexcept {
  if (export_eps_) {
    for (uint32_t i = 0u; i < opts_.max_endpoints; ++i) {
      export_eps_[i].~ExportEndpoint();
    }
    pal::Free(export_eps_);
    export_eps_ = nullptr;
  }
  if (import_eps_) {
    for (uint32_t i = 0u; i < opts_.max_endpoints; ++i) {
      import_eps_[i].~ImportEndpoint();
    }
    pal::Free(import_eps_);
    import_eps_ = nullptr;
  }
  if (arq_slots_) {
    for (uint32_t i = 0u; i < opts_.arq_window_size; ++i) {
      if (arq_slots_[i].wire_buf) {
        pal::Free(arq_slots_[i].wire_buf);
        arq_slots_[i].wire_buf = nullptr;
      }
      arq_slots_[i].~ArqSlot();
    }
    pal::Free(arq_slots_);
    arq_slots_ = nullptr;
  }
  if (export_rules_) {
    pal::Free(export_rules_);
    export_rules_ = nullptr;
  }
  if (import_rules_) {
    pal::Free(import_rules_);
    import_rules_ = nullptr;
  }
  if (sample_scratch_) {
    pal::Free(sample_scratch_);
    sample_scratch_ = nullptr;
  }
  if (wire_scratch_) {
    pal::Free(wire_scratch_);
    wire_scratch_ = nullptr;
  }
  if (raw_scratch_) {
    pal::Free(raw_scratch_);
    raw_scratch_ = nullptr;
  }
  if (rx_cobs_buf_) {
    pal::Free(rx_cobs_buf_);
    rx_cobs_buf_ = nullptr;
  }
  if (tx_ring_storage_) {
    pal::Free(tx_ring_storage_);
    tx_ring_storage_ = nullptr;
  }
  node_ = nullptr;
  transport_ = nullptr;
  export_rule_count_ = 0u;
  import_rule_count_ = 0u;
  initialized_ = false;
}

umx_err Bridge::AddExportRule(const ExportRule &rule) noexcept {
  if (!initialized_) return UMX_ERR_INVALID;
  if (export_rule_count_ >= opts_.max_rules) return UMX_ERR_FULL;
  StoredExportRule &dst = export_rules_[export_rule_count_++];
  CopyBounded(dst.local_prefix, sizeof(dst.local_prefix),
              (rule.local_prefix && rule.local_prefix[0] != '\0')
                  ? rule.local_prefix
                  : "/");
  CopyBounded(dst.remote_prefix, sizeof(dst.remote_prefix), rule.remote_prefix);
  dst.min_interval_ns = rule.min_interval_ns;
  dst.reliable = rule.reliable;
  dst.require_exportable = rule.require_exportable;
  dst.consume = rule.consume;
  force_discovery_ = true;
  return UMX_OK;
}

umx_err Bridge::AddImportRule(const ImportRule &rule) noexcept {
  if (!initialized_) return UMX_ERR_INVALID;
  if (import_rule_count_ >= opts_.max_rules) return UMX_ERR_FULL;
  StoredImportRule &dst = import_rules_[import_rule_count_++];
  CopyBounded(dst.remote_prefix, sizeof(dst.remote_prefix),
              (rule.remote_prefix && rule.remote_prefix[0] != '\0')
                  ? rule.remote_prefix
                  : "/");
  CopyBounded(dst.local_prefix, sizeof(dst.local_prefix), rule.local_prefix);
  dst.auto_create_mode = rule.auto_create_mode;
  dst.queue_depth = rule.queue_depth;
  dst.arena_bytes = rule.arena_bytes;
  dst.overflow = rule.overflow;
  dst.durability = rule.durability;
  dst.local_scope = rule.local_scope;
  return UMX_OK;
}

void Bridge::RefreshDiscovery() noexcept { force_discovery_ = true; }

uint32_t Bridge::PendingArqCount() const noexcept {
  if (!initialized_ || !arq_slots_) return 0u;
  uint32_t n = 0u;
  for (uint32_t i = 0u; i < opts_.arq_window_size; ++i) {
    if (arq_slots_[i].active) ++n;
  }
  return n;
}

bool Bridge::EnqueueWireBytes(const uint8_t *wire, size_t wire_len) noexcept {
  if (!wire || wire_len == 0u) return false;
  if (tx_ring_.WriteAll(wire, wire_len)) {
    FlushTx();
    return true;
  }
  // Try flushing once to free space in TX ring, then retry
  FlushTx();
  if (tx_ring_.WriteAll(wire, wire_len)) {
    FlushTx();
    return true;
  }
  return false;
}

void Bridge::FlushTx() noexcept {
  if (!transport_) return;
  for (uint32_t iter = 0u; iter < 64u; ++iter) {
    auto sp = tx_ring_.Peek();
    if (!sp.valid()) break;
    const size_t n = transport_->Write(sp.data, sp.size);
    if (n == 0u) break;
    tx_ring_.Consume(sp, static_cast<uint32_t>(n));
    stats_.tx_bytes += n;
  }
}

void Bridge::SendAck(uint32_t ack_seq) noexcept {
  LinkFrameHeader hdr{};
  hdr.version = kLinkProtocolVersion;
  hdr.frame_type = FrameType::kAck;
  hdr.link_flags = kLinkFlagNone;
  hdr.link_seq = ack_seq;

  uint8_t ack_raw[kLinkMinRawFrameBytes];
  uint8_t ack_wire[MaxWireFrameBytes(0u, 0u)];
  const size_t wlen =
      EncodeWireFrame(hdr, nullptr, nullptr, ack_raw, sizeof(ack_raw), ack_wire,
                      sizeof(ack_wire));
  if (wlen > 0u && EnqueueWireBytes(ack_wire, wlen)) {
    ++stats_.tx_acks;
  }
}

void Bridge::HandleAckFrame(uint32_t ack_seq) noexcept {
  ++stats_.rx_acks;
  if (!arq_slots_) return;
  for (uint32_t i = 0u; i < opts_.arq_window_size; ++i) {
    if (arq_slots_[i].active && arq_slots_[i].seq == ack_seq) {
      arq_slots_[i].active = false;
      return;
    }
  }
}

bool Bridge::CheckAndRecordReliableSeq(uint32_t seq) noexcept {
  if (!rx_rel_init_) {
    rx_rel_init_ = true;
    rx_rel_high_seq_ = seq;
    rx_rel_window_mask_ = 1ULL;
    return true;
  }
  if (seq == rx_rel_high_seq_) {
    return false;  // Duplicate of highest seen
  }
  if (SeqDiffIsForward(seq, rx_rel_high_seq_)) {
    const uint32_t shift = seq - rx_rel_high_seq_;
    if (shift >= 64u) {
      rx_rel_window_mask_ = 1ULL;
    } else {
      rx_rel_window_mask_ = (rx_rel_window_mask_ << shift) | 1ULL;
    }
    rx_rel_high_seq_ = seq;
    return true;
  }
  // Older than rx_rel_high_seq_: check 64-seq sliding dedup bitmap
  const uint32_t back = rx_rel_high_seq_ - seq;
  if (back >= 64u) {
    return false;  // Too old — treat as duplicate
  }
  const uint64_t bit = 1ULL << back;
  if ((rx_rel_window_mask_ & bit) != 0u) {
    return false;  // Already seen
  }
  rx_rel_window_mask_ |= bit;
  return true;
}

void Bridge::CheckBestEffortSeq(uint32_t seq) noexcept {
  if (!rx_be_init_) {
    rx_be_init_ = true;
    rx_be_expected_seq_ = seq + 1u;
    return;
  }
  if (seq == rx_be_expected_seq_) {
    rx_be_expected_seq_ = seq + 1u;
    return;
  }
  if (SeqDiffIsForward(seq, rx_be_expected_seq_)) {
    stats_.rx_seq_gaps += static_cast<uint64_t>(seq - rx_be_expected_seq_);
    rx_be_expected_seq_ = seq + 1u;
  }
}

Bridge::ImportEndpoint *Bridge::FindOrCreateImportEndpoint(
    const char *local_topic, const StoredImportRule &rule,
    const LinkFrameHeader &hdr) noexcept {
  ImportEndpoint *free_slot = nullptr;
  for (uint32_t i = 0u; i < opts_.max_endpoints; ++i) {
    if (import_eps_[i].active) {
      if (::strcmp(import_eps_[i].local_topic, local_topic) == 0) {
        return &import_eps_[i];
      }
    } else if (!free_slot) {
      free_slot = &import_eps_[i];
    }
  }
  if (!free_slot) return nullptr;

  // Prefer attaching to an already-existing local channel (subscriber-first!)
  RawPublisher pub = node_->AdvertiseRaw(local_topic);
  if (!pub.valid() && pub.error() == UMX_ERR_NOT_FOUND) {
    RawChannelConfig cfg{};
    cfg.mode = rule.auto_create_mode;
    cfg.type_hash = hdr.type_hash;
    cfg.payload_size = (hdr.payload_len > 0u) ? hdr.payload_len : 1u;
    cfg.payload_align = 8u;
    cfg.queue_depth = rule.queue_depth;
    cfg.arena_bytes = rule.arena_bytes;
    cfg.overflow = rule.overflow;
    cfg.durability = rule.durability;
    cfg.scope = rule.local_scope;
    cfg.encoding = hdr.encoding;
    pub = node_->AdvertiseRaw(local_topic, cfg);
  }
  if (!pub.valid()) {
    ++stats_.rx_import_errors;
    return nullptr;
  }

  // Type hash safety verification when local channel already existed
  if (hdr.type_hash != 0u && pub.contract() != nullptr &&
      pub.contract()->type_hash != 0u &&
      pub.contract()->type_hash != hdr.type_hash) {
    pub.Close();
    ++stats_.rx_import_errors;
    return nullptr;
  }

  CopyBounded(free_slot->local_topic, sizeof(free_slot->local_topic),
              local_topic);
  free_slot->pub = static_cast<RawPublisher &&>(pub);
  free_slot->active = true;
  return free_slot;
}

bool Bridge::HandleDecodedFrame(const DecodedFrame &frame) noexcept {
  if (frame.header.frame_type == FrameType::kAck) {
    HandleAckFrame(frame.header.link_seq);
    return true;
  }
  if (frame.header.frame_type == FrameType::kHeartbeat) {
    ++stats_.rx_frames;
    return true;
  }
  if (frame.header.frame_type != FrameType::kData) {
    return false;
  }

  ++stats_.rx_frames;

  const bool is_reliable =
      (frame.header.link_flags & kLinkFlagReliable) != 0u;
  if (is_reliable) {
    // Always ACK valid reliable frames (even duplicates whose prior ACK may have
    // been lost on the UART!)
    SendAck(frame.header.link_seq);
    if (!CheckAndRecordReliableSeq(frame.header.link_seq)) {
      ++stats_.rx_duplicates;
      return true;
    }
  } else {
    CheckBestEffortSeq(frame.header.link_seq);
  }

  if (frame.header.topic_len == 0u ||
      frame.header.topic_len > kLinkMaxTopicLen || !frame.topic) {
    ++stats_.rx_import_errors;
    return false;
  }

  char wire_topic[kLinkMaxTopicLen + 1u];
  ::memcpy(wire_topic, frame.topic, frame.header.topic_len);
  wire_topic[frame.header.topic_len] = '\0';

  // Match first ImportRule & remap topic path
  char local_topic[kLinkMaxTopicLen + 1u];
  const StoredImportRule *matched_rule = nullptr;
  for (uint32_t i = 0u; i < import_rule_count_; ++i) {
    if (RemapTopicPath(wire_topic, import_rules_[i].remote_prefix,
                       import_rules_[i].local_prefix, local_topic,
                       sizeof(local_topic))) {
      matched_rule = &import_rules_[i];
      break;
    }
  }
  if (!matched_rule) {
    return true;  // Filtered out by import policy (not an error)
  }

  ImportEndpoint *ep =
      FindOrCreateImportEndpoint(local_topic, *matched_rule, frame.header);
  if (!ep) return false;

  // Stamp UMX_FLAG_REMOTE so local ExportRules NEVER echo this sample back!
  const uint16_t flags =
      static_cast<uint16_t>(frame.header.sample_flags | UMX_FLAG_REMOTE);
  const umx_err prc = ep->pub.Publish(frame.payload, frame.header.payload_len,
                                      frame.header.stamp_ns, flags);
  if (prc != UMX_OK) {
    ++stats_.rx_import_errors;
  }
  return true;
}

void Bridge::ProcessCobsBlock(const uint8_t *block, size_t len) noexcept {
  DecodedFrame frame{};
  const DecodeError err =
      DecodeWireFrame(block, len, raw_scratch_, raw_scratch_cap_, &frame);
  if (err == DecodeError::kOk) {
    (void)HandleDecodedFrame(frame);
  } else if (err == DecodeError::kBadCrc) {
    ++stats_.rx_crc_errors;
    ++stats_.rx_resyncs;
  } else {
    ++stats_.rx_cobs_errors;
    ++stats_.rx_resyncs;
  }
}

uint32_t Bridge::DrainRx() noexcept {
  if (!transport_) return 0u;
  uint32_t handled = 0u;
  uint8_t chunk[256];

  for (uint32_t iter = 0u; iter < 64u; ++iter) {
    const size_t n = transport_->Read(chunk, sizeof(chunk));
    if (n == 0u) break;
    stats_.rx_bytes += n;

    for (size_t i = 0u; i < n; ++i) {
      const uint8_t b = chunk[i];
      if (b == kFrameDelimiter) {
        if (rx_oversize_) {
          rx_oversize_ = false;
          rx_cobs_pos_ = 0u;
          ++stats_.rx_resyncs;
        } else if (rx_cobs_pos_ > 0u) {
          const uint64_t before = stats_.rx_frames + stats_.rx_acks;
          ProcessCobsBlock(rx_cobs_buf_, rx_cobs_pos_);
          if (stats_.rx_frames + stats_.rx_acks > before) ++handled;
          rx_cobs_pos_ = 0u;
        }
      } else {
        if (!rx_oversize_) {
          if (rx_cobs_pos_ < rx_cobs_cap_) {
            rx_cobs_buf_[rx_cobs_pos_++] = b;
          } else {
            rx_oversize_ = true;
            ++stats_.rx_oversize_errors;
          }
        }
      }
    }
  }
  return handled;
}

Bridge::ArqSlot *Bridge::FindFreeArqSlot() noexcept {
  if (!arq_slots_) return nullptr;
  for (uint32_t i = 0u; i < opts_.arq_window_size; ++i) {
    if (!arq_slots_[i].active) return &arq_slots_[i];
  }
  return nullptr;
}

void Bridge::ProcessArqTimeouts(uint64_t now_ns) noexcept {
  if (!arq_slots_) return;
  for (uint32_t i = 0u; i < opts_.arq_window_size; ++i) {
    ArqSlot &slot = arq_slots_[i];
    if (!slot.active) continue;
    if (now_ns < slot.last_tx_ns ||
        (now_ns - slot.last_tx_ns) < opts_.arq_rto_ns) {
      continue;
    }
    if (opts_.arq_max_retries > 0u && slot.retries >= opts_.arq_max_retries) {
      slot.active = false;
      ++stats_.tx_drops;
      continue;
    }
    if (EnqueueWireBytes(slot.wire_buf, slot.wire_len)) {
      slot.last_tx_ns = now_ns;
      ++slot.retries;
      ++stats_.tx_retransmits;
    }
  }
}

bool Bridge::DiscoveryCb(const TopicInfo *info_ptr, void *ctx) noexcept {
  auto *self = static_cast<Bridge *>(ctx);
  if (!self || !info_ptr) return false;
  const TopicInfo &info = *info_ptr;

  // Skip if already attached
  for (uint32_t i = 0u; i < self->opts_.max_endpoints; ++i) {
    if (self->export_eps_[i].active &&
        ::strcmp(self->export_eps_[i].local_topic, info.topic) == 0) {
      return true;
    }
  }

  // Match first export rule
  char remote_topic[kLinkMaxTopicLen + 1u];
  uint32_t matched_idx = self->export_rule_count_;
  for (uint32_t r = 0u; r < self->export_rule_count_; ++r) {
    const StoredExportRule &rule = self->export_rules_[r];
    if (rule.require_exportable && info.scope != Scope::kExportable) {
      continue;
    }
    if (RemapTopicPath(info.topic, rule.local_prefix, rule.remote_prefix,
                       remote_topic, sizeof(remote_topic))) {
      matched_idx = r;
      break;
    }
  }
  if (matched_idx >= self->export_rule_count_) return true;

  // Find free endpoint slot
  ExportEndpoint *slot = nullptr;
  for (uint32_t i = 0u; i < self->opts_.max_endpoints; ++i) {
    if (!self->export_eps_[i].active) {
      slot = &self->export_eps_[i];
      break;
    }
  }
  if (!slot) return false;

  const StoredExportRule &rule = self->export_rules_[matched_idx];
  SubscribeOptions sopts{};
  sopts.consume = rule.consume;
  sopts.delivery = DeliveryMode::kBestEffort;
  sopts.start_pos = StartPosition::kFromEarliest;

  RawSubscriber sub = self->node_->SubscribeRaw(info.topic, sopts);
  if (!sub.valid()) return true;

  // Double-check contract scope
  if (rule.require_exportable && sub.contract() != nullptr &&
      sub.contract()->scope != static_cast<uint8_t>(Scope::kExportable)) {
    sub.Close();
    return true;
  }

  CopyBounded(slot->local_topic, sizeof(slot->local_topic), info.topic);
  CopyBounded(slot->remote_topic, sizeof(slot->remote_topic), remote_topic);
  slot->rule_idx = matched_idx;
  slot->last_sent_ns = 0u;
  slot->sub = static_cast<RawSubscriber &&>(sub);
  slot->active = true;
  return true;
}

void Bridge::DiscoverExports(uint64_t now_ns) noexcept {
  if (export_rule_count_ == 0u) return;
  if (!force_discovery_ && last_discovery_ns_ != 0u &&
      now_ns >= last_discovery_ns_ &&
      (now_ns - last_discovery_ns_) < opts_.discovery_interval_ns) {
    return;
  }
  force_discovery_ = false;
  last_discovery_ns_ = now_ns;
  (void)node_->ListTopics("/", &Bridge::DiscoveryCb, this);
}

uint32_t Bridge::PollExports(uint64_t now_ns) noexcept {
  uint32_t sent = 0u;
  for (uint32_t i = 0u; i < opts_.max_endpoints; ++i) {
    ExportEndpoint &ep = export_eps_[i];
    if (!ep.active || !ep.sub.valid()) continue;
    const StoredExportRule &rule = export_rules_[ep.rule_idx];

    for (uint32_t burst = 0u; burst < 16u; ++burst) {
      if (!ep.sub.HasData()) break;

      // For reliable routes, ensure an ARQ slot & TX ring headroom exist
      // BEFORE popping the sample so we don't drop locally!
      ArqSlot *arq = nullptr;
      if (rule.reliable) {
        arq = FindFreeArqSlot();
        if (!arq) break;
      }

      // Rate-limiting check BEFORE taking when non-throttled? Wait: if we
      // throttle a high-rate stream, we SHOULD drain stale samples so the
      // local ring doesn't build lag, while only transmitting when interval elapsed!
      SampleMeta meta{};
      const umx_err trc = ep.sub.TryTake(
          sample_scratch_, static_cast<uint32_t>(sample_scratch_cap_), &meta);
      if (trc == UMX_ERR_EMPTY) break;
      if (trc != UMX_OK) {
        ++stats_.tx_drops;
        break;
      }

      // Anti-echo protection: NEVER re-export a sample stamped UMX_FLAG_REMOTE!
      if ((meta.flags & UMX_FLAG_REMOTE) != 0u) {
        continue;
      }

      // Rate limiting (`min_interval_ns`)
      if (rule.min_interval_ns > 0u && ep.last_sent_ns != 0u &&
          now_ns >= ep.last_sent_ns &&
          (now_ns - ep.last_sent_ns) < rule.min_interval_ns) {
        continue;
      }

      const size_t topic_len = ::strlen(ep.remote_topic);
      LinkFrameHeader hdr{};
      hdr.version = kLinkProtocolVersion;
      hdr.frame_type = FrameType::kData;
      hdr.link_flags = rule.reliable ? kLinkFlagReliable : kLinkFlagNone;
      hdr.encoding = ep.sub.contract()
                         ? static_cast<Encoding>(ep.sub.contract()->encoding)
                         : Encoding::kRawBytes;
      hdr.sample_flags = meta.flags;
      hdr.topic_len = static_cast<uint16_t>(topic_len);
      hdr.link_seq = rule.reliable ? (++tx_rel_seq_) : (++tx_be_seq_);
      hdr.type_hash = ep.sub.contract() ? ep.sub.contract()->type_hash : 0u;
      hdr.source_id = meta.source_id;
      hdr.payload_len = meta.payload_len;
      hdr.stamp_ns = meta.stamp_ns;

      const size_t wire_len = EncodeWireFrame(
          hdr, ep.remote_topic, sample_scratch_, raw_scratch_, raw_scratch_cap_,
          wire_scratch_, wire_scratch_cap_);
      if (wire_len == 0u) {
        ++stats_.tx_drops;
        continue;
      }

      if (rule.reliable) {
        // Save in ARQ slot even if initial TX ring write is temporarily full —
        // ARQ timeout will retransmit cleanly!
        ::memcpy(arq->wire_buf, wire_scratch_, wire_len);
        arq->seq = hdr.link_seq;
        arq->wire_len = static_cast<uint32_t>(wire_len);
        arq->retries = 0u;
        arq->last_tx_ns = now_ns;
        arq->active = true;
        if (EnqueueWireBytes(wire_scratch_, wire_len)) {
          ++stats_.tx_frames;
          ++sent;
        }
        ep.last_sent_ns = now_ns;
      } else {
        if (EnqueueWireBytes(wire_scratch_, wire_len)) {
          ++stats_.tx_frames;
          ++sent;
          ep.last_sent_ns = now_ns;
        } else {
          ++stats_.tx_drops;
        }
      }
    }
  }
  return sent;
}

uint32_t Bridge::Poll() noexcept {
  if (!initialized_) return 0u;
  const uint64_t now_ns = pal::MonotonicTimeNs();
  FlushTx();
  const uint32_t rx_n = DrainRx();
  ProcessArqTimeouts(now_ns);
  DiscoverExports(now_ns);
  const uint32_t tx_n = PollExports(now_ns);
  FlushTx();
  return rx_n + tx_n;
}

}  // namespace link
}  // namespace umx
