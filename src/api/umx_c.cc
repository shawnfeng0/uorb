#include <umx/umx_c.h>

#include <string.h>

#include <umx/node.h>
#include <umx_pal/pal.h>

struct umx_node_s {
  umx::Node impl;
  explicit umx_node_s(const umx::NodeOptions &o) noexcept : impl(o) {}
};

struct umx_pub_s {
  umx::RawPublisher impl;
  explicit umx_pub_s(umx::RawPublisher &&p) noexcept
      : impl(static_cast<umx::RawPublisher &&>(p)) {}
};

struct umx_sub_s {
  umx::RawSubscriber impl;
  explicit umx_sub_s(umx::RawSubscriber &&s) noexcept
      : impl(static_cast<umx::RawSubscriber &&>(s)) {}
};

struct umx_bytes_pub_s {
  umx::BytesPublisher impl;
  explicit umx_bytes_pub_s(umx::BytesPublisher &&p) noexcept
      : impl(static_cast<umx::BytesPublisher &&>(p)) {}
};

struct umx_bytes_sub_s {
  umx::BytesSubscriber impl;
  explicit umx_bytes_sub_s(umx::BytesSubscriber &&s) noexcept
      : impl(static_cast<umx::BytesSubscriber &&>(s)) {}
};

struct umx_bytes_loan_s {
  umx::BytesLoan impl;
  explicit umx_bytes_loan_s(umx::BytesLoan &&l) noexcept
      : impl(static_cast<umx::BytesLoan &&>(l)) {}
};

struct umx_sample_view_s {
  umx::BytesView impl;
  explicit umx_sample_view_s(umx::BytesView &&v) noexcept
      : impl(static_cast<umx::BytesView &&>(v)) {}
};

struct umx_raw_sub_s {
  umx::RawSubscriber impl;
  explicit umx_raw_sub_s(umx::RawSubscriber &&s) noexcept
      : impl(static_cast<umx::RawSubscriber &&>(s)) {}
};

namespace {

void CopyMetaToC(const umx::SampleMeta &src, umx_sample_meta_t *dst) noexcept {
  if (!dst) return;
  dst->seq = src.seq;
  dst->epoch = src.epoch;
  dst->published_ns = src.published_ns;
  dst->stamp_ns = src.stamp_ns;
  dst->source_id = src.source_id;
  dst->payload_len = src.payload_len;
  dst->flags = src.flags;
}

void CopyTopicInfoToC(const umx::TopicInfo &src,
                      umx_topic_info_t *dst) noexcept {
  if (!dst) return;
  ::memset(dst, 0, sizeof(umx_topic_info_t));
  ::memcpy(dst->topic, src.topic, sizeof(dst->topic));
  dst->mode = static_cast<umx_channel_mode_t>(src.mode);
  dst->scope = static_cast<umx_scope_t>(src.scope);
  dst->encoding = static_cast<umx_encoding_t>(src.encoding);
  dst->overflow = static_cast<umx_overflow_policy_t>(src.overflow);
  dst->durability = static_cast<umx_durability_t>(src.durability);
  dst->retention = static_cast<umx_retention_policy_t>(src.retention);
  dst->type_hash = src.type_hash;
  dst->payload_size = src.payload_size;
  dst->queue_depth = src.queue_depth;
  dst->active_pubs = src.active_pubs;
  dst->active_subs = src.active_subs;
  dst->is_shm = src.is_shm;
}

umx::RawChannelConfig MakeInlineRawCfg(const umx_topic_qos_t *qos) noexcept {
  umx::RawChannelConfig cfg{};
  cfg.mode = umx::ChannelMode::kInline;
  cfg.type_hash = qos->type_hash;
  cfg.payload_size = qos->payload_size;
  cfg.payload_align = (qos->payload_align != 0u) ? qos->payload_align : 8u;
  cfg.queue_depth = (qos->queue_depth != 0u) ? qos->queue_depth : 8u;
  cfg.overflow = static_cast<umx::OverflowPolicy>(qos->overflow);
  cfg.durability = static_cast<umx::Durability>(qos->durability);
  cfg.scope = static_cast<umx::Scope>(qos->scope);
  cfg.encoding = static_cast<umx::Encoding>(qos->encoding);
  cfg.retention = static_cast<umx::RetentionPolicy>(qos->retention);
  return cfg;
}

umx::BytesTopicQos MakeBytesQos(const umx_bytes_qos_t *qos) noexcept {
  umx::BytesTopicQos out{};
  if (!qos) return out;
  out.queue_depth = (qos->queue_depth != 0u) ? qos->queue_depth : 8u;
  out.arena_bytes = (qos->arena_bytes != 0u) ? qos->arena_bytes : 65536u;
  out.payload_align = (qos->payload_align != 0u) ? qos->payload_align : 64u;
  out.max_payload_size = qos->max_payload_size;
  out.max_subscribers = (qos->max_subscribers != 0u) ? qos->max_subscribers : 8u;
  out.overflow = static_cast<umx::OverflowPolicy>(qos->overflow);
  out.durability = static_cast<umx::Durability>(qos->durability);
  out.scope = static_cast<umx::Scope>(qos->scope);
  out.encoding = static_cast<umx::Encoding>(qos->encoding);
  out.retention = static_cast<umx::RetentionPolicy>(qos->retention);
  return out;
}

umx::SubscribeOptions MakeSubOptions(const umx_sub_options_t *opts) noexcept {
  umx::SubscribeOptions out{};
  if (!opts) return out;
  out.consume = static_cast<umx::ConsumePolicy>(opts->consume);
  out.delivery = static_cast<umx::DeliveryMode>(opts->delivery);
  out.start_pos = static_cast<umx::StartPosition>(opts->start_pos);
  out.group_id = opts->group_id;
  out.owner_id = opts->owner_id;
  return out;
}

struct TopicListBridgeCtx {
  umx_topic_list_cb cb;
  void *user_ctx;
};

bool TopicListBridge(const umx::TopicInfo *info, void *raw_ctx) {
  auto *b = static_cast<TopicListBridgeCtx *>(raw_ctx);
  umx_topic_info_t cinfo{};
  CopyTopicInfoToC(*info, &cinfo);
  return b->cb(&cinfo, b->user_ctx);
}

}  // namespace

extern "C" {

uint32_t umx_type_hash(const char *type_name, uint32_t payload_size,
                       uint32_t payload_align, uint32_t schema_version) {
  uint32_t h = 2166136261u;
  h = umx::detail::Fnv1aMixU32(h, payload_size);
  h = umx::detail::Fnv1aMixU32(h, payload_align);
  h = umx::detail::Fnv1aMixU32(h, schema_version);
  h = umx::detail::Fnv1aMixCStr(h, type_name ? type_name : "");
  return h == 0u ? 1u : h;
}

void umx_node_options_default(umx_node_options_t *opts) {
  if (!opts) return;
  ::memset(opts, 0, sizeof(*opts));
  opts->shm_file_mode = 0600u;
}

void umx_topic_qos_default(umx_topic_qos_t *qos) {
  if (!qos) return;
  ::memset(qos, 0, sizeof(*qos));
  qos->payload_align = 8u;
  qos->queue_depth = 8u;
  qos->overflow = UMX_OVERFLOW_OVERWRITE_OLDEST;
  qos->durability = UMX_DURABILITY_TRANSIENT_LOCAL;
  qos->scope = UMX_SCOPE_MACHINE;
  qos->encoding = UMX_ENCODING_RAW_POD;
}

void umx_bytes_qos_default(umx_bytes_qos_t *qos) {
  if (!qos) return;
  ::memset(qos, 0, sizeof(*qos));
  qos->queue_depth = 8u;
  qos->arena_bytes = 65536u;
  qos->payload_align = 64u;
  qos->max_subscribers = 8u;
  qos->overflow = UMX_OVERFLOW_OVERWRITE_OLDEST;
  qos->durability = UMX_DURABILITY_TRANSIENT_LOCAL;
  qos->scope = UMX_SCOPE_MACHINE;
  qos->encoding = UMX_ENCODING_RAW_BYTES;
  qos->retention = UMX_RETENTION_DEFAULT;
}

void umx_sub_options_default(umx_sub_options_t *opts) {
  if (!opts) return;
  ::memset(opts, 0, sizeof(*opts));
  opts->consume = UMX_CONSUME_SEQUENTIAL;
  opts->delivery = UMX_DELIVERY_AUTO;
  opts->start_pos = UMX_START_AUTO;
}

// ============================================================================
// Node
// ============================================================================

umx_err umx_node_create(const umx_node_options_t *opts, umx_node_t **out_node) {
  if (!out_node) return UMX_ERR_INVALID;
  *out_node = nullptr;

  umx::NodeOptions cpp_opts{};
  if (opts) {
    cpp_opts.domain = opts->domain;
    cpp_opts.shm_dir = opts->shm_dir;
    cpp_opts.source_id = opts->source_id;
    cpp_opts.shm_file_mode =
        (opts->shm_file_mode != 0u) ? opts->shm_file_mode : 0600u;
  }

  auto *n = umx::pal::New<umx_node_s>(cpp_opts);
  if (!n) return UMX_ERR_NO_MEM;
  if (!n->impl.valid()) {
    const umx_err err = n->impl.error();
    umx::pal::Delete(n);
    return err;
  }
  *out_node = n;
  return UMX_OK;
}

void umx_node_destroy(umx_node_t *node) {
  if (node) {
    umx::pal::Delete(node);
  }
}

const char *umx_node_domain(const umx_node_t *node) {
  return node ? node->impl.domain() : "";
}

umx_err umx_node_list_topics(const umx_node_t *node, const char *prefix,
                             umx_topic_list_cb cb, void *ctx) {
  if (!node || !cb) return UMX_ERR_INVALID;
  TopicListBridgeCtx bridge{cb, ctx};
  return node->impl.ListTopics(prefix, &TopicListBridge, &bridge);
}

umx_err umx_node_unlink_topic(const umx_node_t *node, const char *topic) {
  if (!node || !topic) return UMX_ERR_INVALID;
  return node->impl.UnlinkTopic(topic);
}

// ============================================================================
// Fixed-Size Pub/Sub
// ============================================================================

umx_err umx_pub_create(umx_node_t *node, const char *topic,
                       const umx_topic_qos_t *qos, umx_pub_t **out_pub) {
  if (!node || !topic || !qos || !out_pub) return UMX_ERR_INVALID;
  *out_pub = nullptr;
  umx::RawPublisher p = node->impl.AdvertiseRaw(topic, MakeInlineRawCfg(qos));
  if (!p) return p.error();
  auto *handle = umx::pal::New<umx_pub_s>(static_cast<umx::RawPublisher &&>(p));
  if (!handle) return UMX_ERR_NO_MEM;
  *out_pub = handle;
  return UMX_OK;
}

void umx_pub_destroy(umx_pub_t *pub) {
  if (pub) umx::pal::Delete(pub);
}

umx_err umx_pub_publish(umx_pub_t *pub, const void *data, uint32_t len,
                        uint64_t stamp_ns, uint16_t flags) {
  if (!pub) return UMX_ERR_INVALID;
  return pub->impl.Publish(data, len, stamp_ns, flags);
}

uint32_t umx_pub_subscriber_count(const umx_pub_t *pub) {
  return pub ? pub->impl.SubscriberCount() : 0u;
}

umx_err umx_sub_create(umx_node_t *node, const char *topic,
                       const umx_topic_qos_t *qos, umx_consume_policy_t policy,
                       umx_sub_t **out_sub) {
  umx_sub_options_t opts;
  umx_sub_options_default(&opts);
  opts.consume = policy;
  return umx_sub_create_ex(node, topic, qos, &opts, out_sub);
}

umx_err umx_sub_create_ex(umx_node_t *node, const char *topic,
                          const umx_topic_qos_t *qos,
                          const umx_sub_options_t *opts, umx_sub_t **out_sub) {
  if (!node || !topic || !qos || !out_sub) return UMX_ERR_INVALID;
  *out_sub = nullptr;
  umx::RawSubscriber s =
      node->impl.SubscribeRaw(topic, MakeInlineRawCfg(qos), MakeSubOptions(opts));
  if (!s) return s.error();
  auto *handle =
      umx::pal::New<umx_sub_s>(static_cast<umx::RawSubscriber &&>(s));
  if (!handle) return UMX_ERR_NO_MEM;
  *out_sub = handle;
  return UMX_OK;
}

void umx_sub_destroy(umx_sub_t *sub) {
  if (sub) umx::pal::Delete(sub);
}

bool umx_sub_has_data(const umx_sub_t *sub) {
  return sub ? sub->impl.HasData() : false;
}

umx_err umx_sub_wait(const umx_sub_t *sub, int64_t timeout_ns) {
  if (!sub) return UMX_ERR_INVALID;
  return sub->impl.WaitForData(timeout_ns);
}

umx_err umx_sub_try_take(umx_sub_t *sub, void *dst, uint32_t dst_cap,
                         umx_sample_meta_t *meta_out) {
  if (!sub) return UMX_ERR_INVALID;
  umx::SampleMeta m{};
  const umx_err rc = sub->impl.TryTake(dst, dst_cap, meta_out ? &m : nullptr);
  if (meta_out && (rc == UMX_OK || rc == UMX_ERR_NO_MEM)) {
    CopyMetaToC(m, meta_out);
  }
  return rc;
}

umx_err umx_sub_take(umx_sub_t *sub, void *dst, uint32_t dst_cap,
                     int64_t timeout_ns, umx_sample_meta_t *meta_out) {
  if (!sub) return UMX_ERR_INVALID;
  umx::SampleMeta m{};
  const umx_err rc =
      sub->impl.Take(dst, dst_cap, timeout_ns, meta_out ? &m : nullptr);
  if (meta_out && (rc == UMX_OK || rc == UMX_ERR_NO_MEM)) {
    CopyMetaToC(m, meta_out);
  }
  return rc;
}

uint64_t umx_sub_dropped_count(const umx_sub_t *sub) {
  return sub ? sub->impl.dropped_count() : 0u;
}

void umx_sub_set_max_age_ns(umx_sub_t *sub, uint64_t max_age_ns) {
  if (sub) sub->impl.SetMaxAgeNs(max_age_ns);
}

uint64_t umx_sub_expired_count(const umx_sub_t *sub) {
  return sub ? sub->impl.expired_count() : 0u;
}

// ============================================================================
// Variable-Length Zero-Copy Bytes Pub/Sub
// ============================================================================

umx_err umx_bytes_pub_create(umx_node_t *node, const char *topic,
                             const umx_bytes_qos_t *qos,
                             umx_bytes_pub_t **out_pub) {
  if (!node || !topic || !out_pub) return UMX_ERR_INVALID;
  *out_pub = nullptr;
  const uint32_t th = qos ? qos->type_hash : 0u;
  umx::BytesPublisher p = node->impl.AdvertiseBytes(topic, MakeBytesQos(qos), th);
  if (!p) return p.error();
  auto *handle =
      umx::pal::New<umx_bytes_pub_s>(static_cast<umx::BytesPublisher &&>(p));
  if (!handle) return UMX_ERR_NO_MEM;
  *out_pub = handle;
  return UMX_OK;
}

void umx_bytes_pub_destroy(umx_bytes_pub_t *pub) {
  if (pub) umx::pal::Delete(pub);
}

umx_err umx_bytes_pub_publish(umx_bytes_pub_t *pub, const void *data,
                              uint32_t len, uint64_t stamp_ns, uint16_t flags) {
  if (!pub) return UMX_ERR_INVALID;
  return pub->impl.Publish(data, len, stamp_ns, flags);
}

umx_err umx_bytes_pub_loan(umx_bytes_pub_t *pub, uint32_t size,
                           umx_bytes_loan_t **out_loan) {
  if (!pub || !out_loan) return UMX_ERR_INVALID;
  *out_loan = nullptr;
  umx::BytesLoan loan = pub->impl.LoanBytes(size);
  if (!loan) return loan.error();
  auto *handle =
      umx::pal::New<umx_bytes_loan_s>(static_cast<umx::BytesLoan &&>(loan));
  if (!handle) return UMX_ERR_NO_MEM;
  *out_loan = handle;
  return UMX_OK;
}

void *umx_bytes_loan_data(umx_bytes_loan_t *loan) {
  return loan ? loan->impl.data() : nullptr;
}

uint32_t umx_bytes_loan_capacity(const umx_bytes_loan_t *loan) {
  return loan ? loan->impl.capacity() : 0u;
}

umx_err umx_bytes_loan_send(umx_bytes_loan_t *loan, uint32_t actual_len,
                            uint64_t stamp_ns, uint16_t flags) {
  if (!loan) return UMX_ERR_INVALID;
  const umx_err rc = loan->impl.Send(actual_len, stamp_ns, flags);
  umx::pal::Delete(loan);
  return rc;
}

void umx_bytes_loan_discard(umx_bytes_loan_t *loan) {
  if (loan) {
    loan->impl.Discard();
    umx::pal::Delete(loan);
  }
}

umx_err umx_bytes_sub_create(umx_node_t *node, const char *topic,
                             const umx_bytes_qos_t *qos,
                             umx_consume_policy_t policy,
                             umx_bytes_sub_t **out_sub) {
  umx_sub_options_t opts;
  umx_sub_options_default(&opts);
  opts.consume = policy;
  return umx_bytes_sub_create_ex(node, topic, qos, &opts, out_sub);
}

umx_err umx_bytes_sub_create_ex(umx_node_t *node, const char *topic,
                                const umx_bytes_qos_t *qos,
                                const umx_sub_options_t *opts,
                                umx_bytes_sub_t **out_sub) {
  if (!node || !topic || !out_sub) return UMX_ERR_INVALID;
  *out_sub = nullptr;
  const uint32_t th = qos ? qos->type_hash : 0u;
  umx::BytesSubscriber s =
      node->impl.SubscribeBytes(topic, MakeBytesQos(qos), th, MakeSubOptions(opts));
  if (!s) return s.error();
  auto *handle =
      umx::pal::New<umx_bytes_sub_s>(static_cast<umx::BytesSubscriber &&>(s));
  if (!handle) return UMX_ERR_NO_MEM;
  *out_sub = handle;
  return UMX_OK;
}

void umx_bytes_sub_destroy(umx_bytes_sub_t *sub) {
  if (sub) umx::pal::Delete(sub);
}

bool umx_bytes_sub_has_data(const umx_bytes_sub_t *sub) {
  return sub ? sub->impl.HasData() : false;
}

umx_err umx_bytes_sub_wait(const umx_bytes_sub_t *sub, int64_t timeout_ns) {
  if (!sub) return UMX_ERR_INVALID;
  return sub->impl.WaitForData(timeout_ns);
}

umx_err umx_bytes_sub_try_take_view(umx_bytes_sub_t *sub,
                                    umx_sample_view_t **out_view) {
  if (!sub || !out_view) return UMX_ERR_INVALID;
  *out_view = nullptr;
  umx::BytesView view;
  const umx_err rc = sub->impl.TryTakeView(&view);
  if (rc != UMX_OK) return rc;
  auto *handle =
      umx::pal::New<umx_sample_view_s>(static_cast<umx::BytesView &&>(view));
  if (!handle) return UMX_ERR_NO_MEM;
  *out_view = handle;
  return UMX_OK;
}

umx_err umx_bytes_sub_take_view(umx_bytes_sub_t *sub, int64_t timeout_ns,
                                umx_sample_view_t **out_view) {
  if (!sub || !out_view) return UMX_ERR_INVALID;
  *out_view = nullptr;
  umx::BytesView view;
  const umx_err rc = sub->impl.TakeView(&view, timeout_ns);
  if (rc != UMX_OK) return rc;
  auto *handle =
      umx::pal::New<umx_sample_view_s>(static_cast<umx::BytesView &&>(view));
  if (!handle) return UMX_ERR_NO_MEM;
  *out_view = handle;
  return UMX_OK;
}

const void *umx_sample_view_data(const umx_sample_view_t *view) {
  return view ? view->impl.data() : nullptr;
}

uint32_t umx_sample_view_size(const umx_sample_view_t *view) {
  return view ? view->impl.size() : 0u;
}

void umx_sample_view_meta(const umx_sample_view_t *view,
                          umx_sample_meta_t *meta_out) {
  if (view && meta_out) {
    CopyMetaToC(view->impl.meta(), meta_out);
  }
}

void umx_sample_view_release(umx_sample_view_t *view) {
  if (view) {
    view->impl.Release();
    umx::pal::Delete(view);
  }
}

uint64_t umx_bytes_sub_dropped_count(const umx_bytes_sub_t *sub) {
  return sub ? sub->impl.dropped_count() : 0u;
}

void umx_bytes_sub_set_max_age_ns(umx_bytes_sub_t *sub, uint64_t max_age_ns) {
  if (sub) sub->impl.SetMaxAgeNs(max_age_ns);
}

uint64_t umx_bytes_sub_expired_count(const umx_bytes_sub_t *sub) {
  return sub ? sub->impl.expired_count() : 0u;
}

// ============================================================================
// Type-Erased Raw Subscriber
// ============================================================================

umx_err umx_raw_sub_open(umx_node_t *node, const char *topic,
                         umx_consume_policy_t policy, umx_raw_sub_t **out_sub) {
  umx_sub_options_t opts;
  umx_sub_options_default(&opts);
  opts.consume = policy;
  return umx_raw_sub_open_ex(node, topic, &opts, out_sub);
}

umx_err umx_raw_sub_open_ex(umx_node_t *node, const char *topic,
                            const umx_sub_options_t *opts,
                            umx_raw_sub_t **out_sub) {
  if (!node || !topic || !out_sub) return UMX_ERR_INVALID;
  *out_sub = nullptr;
  umx::RawSubscriber s = node->impl.SubscribeRaw(topic, MakeSubOptions(opts));
  if (!s) return s.error();
  auto *handle =
      umx::pal::New<umx_raw_sub_s>(static_cast<umx::RawSubscriber &&>(s));
  if (!handle) return UMX_ERR_NO_MEM;
  *out_sub = handle;
  return UMX_OK;
}

void umx_raw_sub_destroy(umx_raw_sub_t *sub) {
  if (sub) umx::pal::Delete(sub);
}

void umx_raw_sub_info(const umx_raw_sub_t *sub, umx_topic_info_t *info_out) {
  if (sub && info_out) {
    CopyTopicInfoToC(sub->impl.Info(), info_out);
  }
}

bool umx_raw_sub_has_data(const umx_raw_sub_t *sub) {
  return sub ? sub->impl.HasData() : false;
}

umx_err umx_raw_sub_wait(const umx_raw_sub_t *sub, int64_t timeout_ns) {
  if (!sub) return UMX_ERR_INVALID;
  return sub->impl.WaitForData(timeout_ns);
}

umx_err umx_raw_sub_try_take(umx_raw_sub_t *sub, void *dst, uint32_t dst_cap,
                             umx_sample_meta_t *meta_out) {
  if (!sub) return UMX_ERR_INVALID;
  umx::SampleMeta m{};
  const umx_err rc = sub->impl.TryTake(dst, dst_cap, meta_out ? &m : nullptr);
  if (meta_out && (rc == UMX_OK || rc == UMX_ERR_NO_MEM)) {
    CopyMetaToC(m, meta_out);
  }
  return rc;
}

umx_err umx_raw_sub_take(umx_raw_sub_t *sub, void *dst, uint32_t dst_cap,
                         int64_t timeout_ns, umx_sample_meta_t *meta_out) {
  if (!sub) return UMX_ERR_INVALID;
  umx::SampleMeta m{};
  const umx_err rc =
      sub->impl.Take(dst, dst_cap, timeout_ns, meta_out ? &m : nullptr);
  if (meta_out && (rc == UMX_OK || rc == UMX_ERR_NO_MEM)) {
    CopyMetaToC(m, meta_out);
  }
  return rc;
}

void umx_raw_sub_set_max_age_ns(umx_raw_sub_t *sub, uint64_t max_age_ns) {
  if (sub) sub->impl.SetMaxAgeNs(max_age_ns);
}

uint64_t umx_raw_sub_expired_count(const umx_raw_sub_t *sub) {
  return sub ? sub->impl.expired_count() : 0u;
}

}  // extern "C"
