// Demonstrates SubscriptionInterval throttling with the C++ helpers.

#include <inttypes.h>
#include <unistd.h>

#include <cstdio>
#include <thread>

#include "umx_ev/umx_ev.h"
#include "uorb/publication.h"
#include "uorb/subscription_interval.h"
#include "uorb/topics/sensor_accel.h"

void publish_accel_samples() {
  uorb::PublicationData<uorb::msg::sensor_accel> publisher;

  for (int sample_index = 0; sample_index < 20; ++sample_index) {
    auto &sample = publisher.data();
    sample.timestamp = orb_absolute_time_us();
    sample.timestamp_sample = sample.timestamp;
    sample.device_id = 1;
    sample.x = sample_index * 0.1f;
    sample.y = sample_index * 0.2f;
    sample.z = sample_index * 0.3f;
    sample.temperature = 25.0f + sample_index;

    if (publisher.Publish() != ORB_OK) {
      printf("Publish sensor_accel failed\n");
      return;
    }

    usleep(100 * 1000);
  }
}

int main() {
  printf("uORB version: %s\n", orb_version() );

  uorb::SubscriptionInterval<uorb::msg::sensor_accel> subscription(500 * 1000);
  umx_ev_t poll = UMX_EV_INITIALIZER;
  umx_ev_create(&poll);
  umx_ev_source_t src = subscription.event_source();
  umx_ev_add(&poll, &src, 0);

  std::thread publisher(publish_accel_samples);

  for (;;) {
    umx_ev_source_t ready[1] = {UMX_EV_SOURCE_INITIALIZER};
    const int poll_result = umx_ev_loop(&poll, ready, 1, 1000);
    if (poll_result <= 0) {
      break;
    }

    sensor_accel_s sample{};
    if (subscription.Update(sample)) {
      printf("timestamp: %" PRIu64 ", accel: (%.2f, %.2f, %.2f), temp: %.2f\n",
                  sample.timestamp, sample.x, sample.y, sample.z,
                  sample.temperature);
    }
  }

  publisher.join();
  umx_ev_remove(&poll, &src);
  umx_ev_destroy(&poll);
  return 0;
}
