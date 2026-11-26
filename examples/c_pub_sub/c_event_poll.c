#include <stdio.h>
// Demonstrates the C umx_ev_* API with two subscriptions.

#include <pthread.h>
#include <unistd.h>

#include "umx_ev/umx_ev.h"
#include "umx/topics/example_string.h"
#include "umx/topics/sensor_accel.h"

static void *publish_example_string(void *unused) {
  (void)unused;
  umx_pub_t publisher = UMX_PUB_INITIALIZER;
  umx_pub_create(&publisher, UMX_ID(example_string));

  for (int message_index = 0; message_index < 5; ++message_index) {
    struct example_string_s message = {0};
    message.timestamp = umx_absolute_time_us();
    snprintf((char *)message.str, EXAMPLE_STRING_STRING_LENGTH, "string %d", message_index);
    umx_pub_publish(publisher, &message);
    usleep(200 * 1000);
  }

  umx_pub_destroy(&publisher);
  return NULL;
}

static void *publish_sensor_accel(void *unused) {
  (void)unused;
  umx_pub_t publisher = UMX_PUB_INITIALIZER;
  umx_pub_create(&publisher, UMX_ID(sensor_accel));

  for (int sample_index = 0; sample_index < 5; ++sample_index) {
    struct sensor_accel_s sample = {0};
    sample.timestamp = umx_absolute_time_us();
    sample.timestamp_sample = sample.timestamp;
    sample.device_id = 1;
    sample.x = sample_index * 0.1f;
    sample.y = sample_index * 0.2f;
    sample.z = sample_index * 0.3f;
    sample.temperature = 25.0f + sample_index;
    umx_pub_publish(publisher, &sample);
    usleep(350 * 1000);
  }

  umx_pub_destroy(&publisher);
  return NULL;
}

int main(void) {
  printf("UMX version: %s\n", umx_version() );

  umx_sub_t string_sub = UMX_SUB_INITIALIZER;
  umx_sub_t accel_sub = UMX_SUB_INITIALIZER;
  umx_sub_create(&string_sub, UMX_ID(example_string));
  umx_sub_create(&accel_sub, UMX_ID(sensor_accel));
  umx_ev_t base = UMX_EV_INITIALIZER;
  umx_ev_create(&base);

  if (!string_sub._handle || !accel_sub._handle || !base._handle) {
    printf("Failed to create subscriptions or event base\n");
    umx_sub_destroy(&string_sub);
    umx_sub_destroy(&accel_sub);
    umx_ev_destroy(&base);
    return 1;
  }

  enum {
    SRC_EXAMPLE_STRING = 1,
    SRC_SENSOR_ACCEL = 2,
  };

  umx_ev_source_t string_src = umx_sub_event_source(string_sub);
  umx_ev_source_t accel_src = umx_sub_event_source(accel_sub);
  string_src.data.u32 = SRC_EXAMPLE_STRING;
  accel_src.data.u32 = SRC_SENSOR_ACCEL;
  if (umx_ev_add(&base, &string_src, 0) != 0 || umx_ev_add(&base, &accel_src, 0) != 0) {
    printf("Failed to add event sources\n");
    umx_ev_destroy(&base);
    umx_sub_destroy(&string_sub);
    umx_sub_destroy(&accel_sub);
    return 1;
  }

  pthread_t string_publisher;
  pthread_t accel_publisher;
  pthread_create(&string_publisher, NULL, publish_example_string, NULL);
  pthread_create(&accel_publisher, NULL, publish_sensor_accel, NULL);

  for (;;) {
    umx_ev_source_t ready[2] = {UMX_EV_SOURCE_INITIALIZER};
    const int ready_count = umx_ev_loop(&base, ready, 2, 1000);
    if (ready_count <= 0) {
      break;
    }

    for (int ready_index = 0; ready_index < ready_count; ++ready_index) {
      switch (ready[ready_index].data.u32) {
        case SRC_EXAMPLE_STRING: {
          struct example_string_s message = {0};
          if (umx_sub_copy(string_sub, &message) == UMX_OK) {
            printf("example_string: %s\n", message.str);
          }
          break;
        }
        case SRC_SENSOR_ACCEL: {
          struct sensor_accel_s sample = {0};
          if (umx_sub_copy(accel_sub, &sample) == UMX_OK) {
            printf("sensor_accel: (%.2f, %.2f, %.2f), temp: %.2f\n", sample.x,
                   sample.y, sample.z, sample.temperature);
          }
          break;
        }
        default:
          break;
      }
    }
  }

  pthread_join(string_publisher, NULL);
  pthread_join(accel_publisher, NULL);

  umx_ev_remove(&base, &string_src);
  umx_ev_remove(&base, &accel_src);
  umx_ev_destroy(&base);
  umx_sub_destroy(&string_sub);
  umx_sub_destroy(&accel_sub);
  return 0;
}
