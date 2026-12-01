/*
 * Pure C11 demo showing <umx/umx_c.h> fixed-size & zero-copy bytes pub/sub.
 */

#include <umx/umx_c.h>

#include <stdalign.h>
#include <stdio.h>
#include <string.h>

typedef struct {
  uint32_t tick;
  float temp_c;
} temp_sample_t;

int main(void) {
  umx_node_options_t nopts;
  umx_node_options_default(&nopts);
  nopts.domain = "example_c11";
  nopts.source_id = 10u;

  umx_node_t *node = NULL;
  if (umx_node_create(&nopts, &node) != UMX_OK) {
    return 1;
  }

  umx_topic_qos_t qos;
  umx_topic_qos_default(&qos);
  qos.type_hash = umx_type_hash("temp_sample_t", (uint32_t)sizeof(temp_sample_t),
                                (uint32_t)alignof(temp_sample_t), 1u);
  qos.payload_size = (uint32_t)sizeof(temp_sample_t);
  qos.payload_align = (uint32_t)alignof(temp_sample_t);
  qos.scope = UMX_SCOPE_PROCESS;

  umx_pub_t *pub = NULL;
  umx_sub_t *sub = NULL;
  if (umx_pub_create(node, "/sensor/temp", &qos, &pub) != UMX_OK ||
      umx_sub_create(node, "/sensor/temp", &qos, UMX_CONSUME_SEQUENTIAL,
                     &sub) != UMX_OK) {
    return 1;
  }

  temp_sample_t s = {1u, 36.5f};
  (void)umx_pub_publish(pub, &s, (uint32_t)sizeof(s), 0u, UMX_FLAG_NONE);

  temp_sample_t out;
  umx_sample_meta_t meta;
  if (umx_sub_try_take(sub, &out, (uint32_t)sizeof(out), &meta) == UMX_OK) {
    printf("[C11] tick=%u temp=%.1f C (source=%u)\n", out.tick,
           (double)out.temp_c, meta.source_id);
  }

  umx_sub_destroy(sub);
  umx_pub_destroy(pub);
  umx_node_destroy(node);
  return 0;
}
