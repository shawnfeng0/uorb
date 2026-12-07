/*
 * Pure C11 ABI verification test for UMX (compiled with -std=c11 -Wall -Wextra -Werror).
 * Proves that <umx/umx_c.h> and <umx/types.h> have zero C++ dependencies and expose
 * full Node, Fixed Pub/Sub, Zero-Copy Bytes Pub/Sub, Raw Sub, and Discovery functionality.
 */

#include <umx/umx_c.h>

#include <stdalign.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define C_CHECK(cond)                                                          \
  do {                                                                         \
    if (!(cond)) {                                                             \
      fprintf(stderr, "[C11 ABI FAIL] %s:%d: %s\n", __FILE__, __LINE__, #cond);\
      return 1;                                                                \
    }                                                                          \
  } while (0)

typedef struct {
  uint32_t seq_id;
  float vx;
  float vy;
  float vz;
} c_vel_t;

typedef struct {
  int count;
  bool saw_vel;
  bool saw_frame;
} list_ctx_t;

static bool on_topic(const umx_topic_info_t *info, void *raw_ctx) {
  list_ctx_t *ctx = (list_ctx_t *)raw_ctx;
  ctx->count++;
  if (strcmp(info->topic, "/c_test/vel") == 0) {
    ctx->saw_vel = (info->mode == UMX_CHANNEL_INLINE &&
                    info->payload_size == sizeof(c_vel_t));
  } else if (strcmp(info->topic, "/c_test/frame") == 0) {
    ctx->saw_frame = (info->mode == UMX_CHANNEL_ZERO_COPY);
  }
  return true;
}

int main(void) {
  /* 1. Deterministic type hash */
  const uint32_t h1 =
      umx_type_hash("c_vel_t", (uint32_t)sizeof(c_vel_t),
                    (uint32_t)alignof(c_vel_t), 1u);
  const uint32_t h2 =
      umx_type_hash("c_vel_t", (uint32_t)sizeof(c_vel_t),
                    (uint32_t)alignof(c_vel_t), 2u);
  C_CHECK(h1 != 0u);
  C_CHECK(h1 != h2);

  /* 2. Node creation */
  umx_node_options_t nopts;
  umx_node_options_default(&nopts);
  nopts.domain = "c11_abi_test_dom";
  nopts.source_id = 77u;

  umx_node_t *node = NULL;
  C_CHECK(umx_node_create(&nopts, &node) == UMX_OK);
  C_CHECK(node != NULL);
  C_CHECK(strcmp(umx_node_domain(node), "c11_abi_test_dom") == 0);

  /* 3. Fixed-size Pub/Sub with subscriber-first startup */
  umx_topic_qos_t tqos;
  umx_topic_qos_default(&tqos);
  tqos.type_hash = h1;
  tqos.payload_size = (uint32_t)sizeof(c_vel_t);
  tqos.payload_align = (uint32_t)alignof(c_vel_t);
  tqos.queue_depth = 4u;
  tqos.scope = UMX_SCOPE_PROCESS;

  umx_sub_t *sub = NULL;
  C_CHECK(umx_sub_create(node, "/c_test/vel", &tqos, UMX_CONSUME_SEQUENTIAL,
                         &sub) == UMX_OK);
  C_CHECK(sub != NULL);
  C_CHECK(!umx_sub_has_data(sub));

  /* Verify immediate non-blocking timeout returns UMX_ERR_TIMEOUT */
  c_vel_t out_vel;
  memset(&out_vel, 0, sizeof(out_vel));
  C_CHECK(umx_sub_take(sub, &out_vel, (uint32_t)sizeof(out_vel), 0, NULL) ==
          UMX_ERR_TIMEOUT);

  umx_pub_t *pub = NULL;
  C_CHECK(umx_pub_create(node, "/c_test/vel", &tqos, &pub) == UMX_OK);
  C_CHECK(pub != NULL);
  C_CHECK(umx_pub_subscriber_count(pub) == 1u);

  /* Type mismatch rejected */
  umx_topic_qos_t bad_qos = tqos;
  bad_qos.type_hash = h2;
  umx_sub_t *bad_sub = NULL;
  C_CHECK(umx_sub_create(node, "/c_test/vel", &bad_qos, UMX_CONSUME_SEQUENTIAL,
                         &bad_sub) == UMX_ERR_TYPE_MISMATCH);
  C_CHECK(bad_sub == NULL);

  c_vel_t in_vel = {42u, 1.25f, -2.5f, 3.75f};
  C_CHECK(umx_pub_publish(pub, &in_vel, (uint32_t)sizeof(in_vel), 9001ULL,
                          UMX_FLAG_KEYFRAME) == UMX_OK);
  C_CHECK(umx_sub_has_data(sub));

  umx_sample_meta_t meta;
  memset(&meta, 0, sizeof(meta));
  C_CHECK(umx_sub_try_take(sub, &out_vel, (uint32_t)sizeof(out_vel), &meta) ==
          UMX_OK);
  C_CHECK(out_vel.seq_id == 42u);
  C_CHECK(out_vel.vx == 1.25f);
  C_CHECK(meta.stamp_ns == 9001ULL);
  C_CHECK(meta.source_id == 77u);
  C_CHECK(meta.flags == UMX_FLAG_KEYFRAME);
  C_CHECK(meta.payload_len == sizeof(c_vel_t));
  C_CHECK(umx_sub_dropped_count(sub) == 0u);
  C_CHECK(umx_sub_expired_count(sub) == 0u);

  /* Lifespan (max_age_ns) check via C11 ABI: 1 ns max_age expires old sample */
  umx_sub_set_max_age_ns(sub, 1ULL);
  C_CHECK(umx_pub_publish(pub, &in_vel, (uint32_t)sizeof(in_vel), 9002ULL,
                          UMX_FLAG_NONE) == UMX_OK);
  for (volatile int spin = 0; spin < 20000; ++spin) {
  }
  C_CHECK(umx_sub_try_take(sub, &out_vel, (uint32_t)sizeof(out_vel), NULL) ==
          UMX_ERR_EMPTY);
  C_CHECK(umx_sub_expired_count(sub) == 1u);
  umx_sub_set_max_age_ns(sub, 0ULL);

  /* 4. Variable-length zero-copy Bytes Pub/Sub with Loan + Shrink-on-Send */
  umx_bytes_qos_t bqos;
  umx_bytes_qos_default(&bqos);
  bqos.queue_depth = 4u;
  bqos.arena_bytes = 2048u;
  bqos.payload_align = 16u;
  bqos.scope = UMX_SCOPE_PROCESS;
  bqos.encoding = UMX_ENCODING_RAW_BYTES;

  umx_bytes_pub_t *bpub = NULL;
  umx_bytes_sub_t *bsub = NULL;
  C_CHECK(umx_bytes_pub_create(node, "/c_test/frame", &bqos, &bpub) == UMX_OK);
  C_CHECK(umx_bytes_sub_create(node, "/c_test/frame", &bqos,
                               UMX_CONSUME_SEQUENTIAL, &bsub) == UMX_OK);

  /* Discard a loan first to verify clean release */
  umx_bytes_loan_t *discard_loan = NULL;
  C_CHECK(umx_bytes_pub_loan(bpub, 256u, &discard_loan) == UMX_OK);
  C_CHECK(umx_bytes_loan_capacity(discard_loan) >= 256u);
  umx_bytes_loan_discard(discard_loan);

  /* Loan 512 bytes, write only 14 bytes -> Shrink-on-Send */
  umx_bytes_loan_t *loan = NULL;
  C_CHECK(umx_bytes_pub_loan(bpub, 512u, &loan) == UMX_OK);
  const char payload[] = "c11_zero_copy";
  memcpy(umx_bytes_loan_data(loan), payload, sizeof(payload));
  C_CHECK(umx_bytes_loan_send(loan, (uint32_t)sizeof(payload), 7777ULL,
                              UMX_FLAG_REMOTE) == UMX_OK);
  C_CHECK(umx_bytes_sub_has_data(bsub));

  umx_sample_view_t *view = NULL;
  C_CHECK(umx_bytes_sub_try_take_view(bsub, &view) == UMX_OK);
  C_CHECK(umx_bytes_sub_dropped_count(bsub) == 0u);
  C_CHECK(view != NULL);
  C_CHECK(umx_sample_view_size(view) == sizeof(payload));
  C_CHECK(memcmp(umx_sample_view_data(view), payload, sizeof(payload)) == 0);
  memset(&meta, 0, sizeof(meta));
  umx_sample_view_meta(view, &meta);
  C_CHECK(meta.stamp_ns == 7777ULL);
  C_CHECK(meta.flags == UMX_FLAG_REMOTE);
  umx_sample_view_release(view);

  /* 5. Type-erased Raw Subscriber auto-detects both channels */
  umx_raw_sub_t *rsub_vel = NULL;
  C_CHECK(umx_raw_sub_open(node, "/c_test/vel", UMX_CONSUME_SEQUENTIAL,
                           &rsub_vel) == UMX_OK);
  umx_topic_info_t info;
  umx_raw_sub_info(rsub_vel, &info);
  C_CHECK(strcmp(info.topic, "/c_test/vel") == 0);
  C_CHECK(info.mode == UMX_CHANNEL_INLINE);
  C_CHECK(info.type_hash == h1);

  /* Buffer too small -> UMX_ERR_NO_MEM + payload_len populated */
  uint8_t small_buf[4];
  C_CHECK(umx_raw_sub_try_take(rsub_vel, small_buf, (uint32_t)sizeof(small_buf),
                               &meta) == UMX_ERR_NO_MEM);
  C_CHECK(meta.payload_len == sizeof(c_vel_t));

  c_vel_t raw_vel;
  memset(&raw_vel, 0, sizeof(raw_vel));
  C_CHECK(umx_raw_sub_try_take(rsub_vel, &raw_vel, (uint32_t)sizeof(raw_vel),
                               &meta) == UMX_OK);
  C_CHECK(raw_vel.seq_id == 42u);

  /* 6. Topic Discovery via umx_node_list_topics */
  list_ctx_t lctx = {0, false, false};
  C_CHECK(umx_node_list_topics(node, "/c_test", &on_topic, &lctx) == UMX_OK);
  C_CHECK(lctx.count == 2);
  C_CHECK(lctx.saw_vel);
  C_CHECK(lctx.saw_frame);

  /* 7. v0.2 Kafka-style mixed delivery, AtLeastOneConsumed, & consumer groups */
  umx_topic_qos_t kqos;
  umx_topic_qos_default(&kqos);
  kqos.type_hash = h1;
  kqos.payload_size = sizeof(c_vel_t);
  kqos.payload_align = 4u;
  kqos.queue_depth = 2u;
  kqos.overflow = UMX_OVERFLOW_OVERWRITE_OLDEST;
  kqos.durability = UMX_DURABILITY_VOLATILE;
  kqos.retention = UMX_RETENTION_AT_LEAST_ONE;
  kqos.scope = UMX_SCOPE_PROCESS;

  umx_pub_t *kpub = NULL;
  C_CHECK(umx_pub_create(node, "/c_test/kafka", &kqos, &kpub) == UMX_OK);

  c_vel_t kv1 = {101u, 1.0f, 2.0f, 0.0f};
  c_vel_t kv2 = {102u, 3.0f, 4.0f, 0.0f};
  c_vel_t kv3 = {103u, 5.0f, 6.0f, 0.0f};
  C_CHECK(umx_pub_publish(kpub, &kv1, sizeof(kv1), 0u, 0u) == UMX_OK);
  C_CHECK(umx_pub_publish(kpub, &kv2, sizeof(kv2), 0u, 0u) == UMX_OK);
  C_CHECK(umx_pub_publish(kpub, &kv3, sizeof(kv3), 0u, 0u) == UMX_ERR_FULL);

  umx_sub_options_t gopts;
  umx_sub_options_default(&gopts);
  gopts.delivery = UMX_DELIVERY_STRICT;
  gopts.start_pos = UMX_START_AUTO;
  gopts.group_id = 55u;

  umx_sub_t *gw1 = NULL;
  umx_sub_t *gw2 = NULL;
  C_CHECK(umx_sub_create_ex(node, "/c_test/kafka", &kqos, &gopts, &gw1) == UMX_OK);
  C_CHECK(umx_sub_create_ex(node, "/c_test/kafka", &kqos, &gopts, &gw2) == UMX_OK);

  c_vel_t kout1, kout2;
  memset(&kout1, 0, sizeof(kout1));
  memset(&kout2, 0, sizeof(kout2));
  C_CHECK(umx_sub_try_take(gw1, &kout1, sizeof(kout1), NULL) == UMX_OK);
  C_CHECK(umx_sub_try_take(gw2, &kout2, sizeof(kout2), NULL) == UMX_OK);
  C_CHECK(kout1.seq_id == 101u && kout2.seq_id == 102u);
  C_CHECK(umx_pub_publish(kpub, &kv3, sizeof(kv3), 0u, 0u) == UMX_OK);

  umx_sub_destroy(gw2);
  umx_sub_destroy(gw1);
  umx_pub_destroy(kpub);

  /* Teardown */
  umx_raw_sub_destroy(rsub_vel);
  umx_bytes_sub_destroy(bsub);
  umx_bytes_pub_destroy(bpub);
  umx_sub_destroy(sub);
  umx_pub_destroy(pub);
  umx_node_destroy(node);

  printf("[PASS] UMX pure C11 ABI test suite passed!\n");
  return 0;
}
