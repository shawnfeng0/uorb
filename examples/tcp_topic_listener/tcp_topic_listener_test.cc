//
// Copyright (c) 2021 shawnfeng. All rights reserved.
//

#include <unistd.h>

#include <iostream>
#include <sstream>
#include <thread>

#include "umx_ev/umx_ev.h"
#include "umx/publication.h"
#include "umx/publication_multi.h"
#include "umx/subscription.h"
#include "umx/subscription_interval.h"
#include "umx/topics/example_string.h"
#include "umx/topics/msg_template.h"
#include "umx/topics/sensor_accel.h"
#include "umx/topics/sensor_gyro.h"
#include "umx/topics/umx_topics.h"
#include "umx_tcp_listener.h"

template <const umx_metadata &T>
[[noreturn]] static void thread_publisher() {
  umx::PublicationData<T> publication_data;

  while (true) {
    auto &data = publication_data.data();

    data.timestamp = umx_absolute_time_us();

    if (publication_data.Publish() != UMX_OK) {
      printf("Publish error\n");
    }

    usleep(1 * 1000 * 1000);
  }
  printf("Publication over.\n");
}

[[noreturn]] static void thread_publisher_sensor_accel() {
  umx::PublicationData<umx::msg::sensor_accel> publication_data;

  while (true) {
    auto &data = publication_data.data();

    data.timestamp = umx_absolute_time_us();
    data.timestamp_sample = data.timestamp;
    data.device_id = 10;
    data.x += 1;
    data.y += 2;
    data.z += 3;
    data.temperature += 4;

    if (publication_data.Publish() != UMX_OK) {
      printf("Publish error\n");
    }

    usleep(1 * 1000);
  }
  printf("Publication over.\n");
}

template <const umx_metadata &T>
[[noreturn]] static void thread_subscriber() {
  umx::SubscriptionData<T> subscription_data;

  int timeout_ms = 2000;

  umx_ev_t poll = UMX_EV_INITIALIZER;
  umx_ev_create(&poll);
  umx_ev_source_t src = subscription_data.event_source();
  umx_ev_add(&poll, &src, 0);

  while (true) {
    umx_ev_source_t ready[1] = {UMX_EV_SOURCE_INITIALIZER};
    if (0 < umx_ev_loop(&poll, ready, 1, timeout_ms)) {
      if (subscription_data.Update()) {
        //        auto data = sub_example_string.data();
        //        printf("timestamp: %" PRIu64 "[us]", data.timestamp "\n");
      }
    }
  }
}

int main(int, char *[]) {
  printf("UMX version: %s\n", umx_version() );

  std::thread{thread_publisher_sensor_accel}.detach();

  for (int i = 0; i < 3; ++i)
    std::thread{thread_publisher<umx::msg::example_string>}.detach();

  for (int i = 0; i < 3; ++i)
    std::thread{thread_publisher<umx::msg::sensor_accel>}.detach();
  for (int i = 0; i < 3; ++i)
    std::thread{thread_subscriber<umx::msg::example_string>}.detach();

  for (int i = 0; i < 3; ++i)
    std::thread{thread_subscriber<umx::msg::sensor_accel>}.detach();

  for (int i = 0; i < 3; ++i)
    std::thread{thread_subscriber<umx::msg::sensor_gyro>}.detach();

  example_string_s example{};
  example.timestamp = umx_absolute_time_us();
  umx_pub_publish_once(&umx::msg::example_string, &example);
  umx_sub_copy_once(&umx::msg::example_string, &example);

  umx_tcp_listener_init(umx_get_topics, 10924);

  // Wait for all threads to finish
  pthread_exit(nullptr);
}
