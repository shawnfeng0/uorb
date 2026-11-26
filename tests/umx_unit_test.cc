/****************************************************************************
 *
 *   Copyright (c) 2012-2015 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

#include "umx_unit_test.h"

#include <gtest/gtest.h>
#include <umx_ev/umx_ev.h>
#include <umx/publication_multi.h>
#include <umx/subscription_interval.h>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <thread>
#include <vector>

namespace UmxTest {

class TestableSubscriptionInterval final : public umx::SubscriptionInterval<umx::msg::umx_test> {
 public:
  using umx::SubscriptionInterval<umx::msg::umx_test>::CalculateNextUpdateTime;
};

TEST_F(UnitTest, subscription_interval_handles_initial_time_less_than_interval) {
  constexpr uint32_t interval_us = 60 * 1000 * 1000;
  constexpr umx_abstime_us now = 1000;

  EXPECT_EQ(TestableSubscriptionInterval::CalculateNextUpdateTime(0, interval_us, now), now);
}

TEST_F(UnitTest, unadvertise) {
  // try to advertise and see whether we get the right instance
  umx_pub_t pfd[4] = {UMX_PUB_INITIALIZER, UMX_PUB_INITIALIZER,
                               UMX_PUB_INITIALIZER, UMX_PUB_INITIALIZER};
  unsigned instance_test[4]{};
  umx_test_s t{};

  for (int i = 0; i < 4; ++i) {
    EXPECT_EQ(umx_pub_create_multi(&pfd[i], UMX_ID(umx_multitest), &instance_test[i]), UMX_OK);
    EXPECT_EQ(instance_test[i], i) << "got wrong instance";
    umx_pub_publish(pfd[i], &t);
  }

  for (auto &i : pfd) {
    umx_pub_destroy(&i);
  }
}

TEST_F(UnitTest, publication_multi_reports_eexist_when_instances_are_full) {
  umx_pub_t publications[UMX_MULTI_MAX_INSTANCES] = {};
  unsigned instances[UMX_MULTI_MAX_INSTANCES]{};

  for (unsigned index = 0; index < UMX_MULTI_MAX_INSTANCES; ++index) {
    EXPECT_EQ(umx_pub_create_multi(&publications[index], UMX_ID(umx_test_medium), &instances[index]), UMX_OK);
    EXPECT_NE(publications[index]._handle, nullptr);
    EXPECT_EQ(instances[index], index);
  }

  unsigned extra_instance = 0;
  umx_pub_t extra_pub = UMX_PUB_INITIALIZER;
  EXPECT_EQ(umx_pub_create_multi(&extra_pub, UMX_ID(umx_test_medium), &extra_instance), UMX_ERR_EXIST);

  for (auto &publication : publications) {
    umx_pub_destroy(&publication);
  }
}

TEST_F(UnitTest, subscription_multi_reports_einval_for_invalid_instance) {
  umx_sub_t subscription = UMX_SUB_INITIALIZER;
  EXPECT_EQ(umx_sub_create_multi(&subscription, UMX_ID(umx_test), UMX_MULTI_MAX_INSTANCES), UMX_ERR_INVALID);
}

TEST_F(UnitTest, rejects_null_arguments) {
  umx_test_s msg{};

  EXPECT_EQ(umx_pub_create(nullptr, UMX_ID(umx_test)), UMX_ERR_INVALID);
  EXPECT_EQ(umx_pub_create_multi(nullptr, UMX_ID(umx_test), nullptr), UMX_ERR_INVALID);
  EXPECT_EQ(umx_sub_create(nullptr, UMX_ID(umx_test)), UMX_ERR_INVALID);
  EXPECT_EQ(umx_sub_create_multi(nullptr, UMX_ID(umx_test), 0), UMX_ERR_INVALID);

  umx_pub_destroy(nullptr);
  umx_sub_destroy(nullptr);

  umx_pub_t empty_pub = UMX_PUB_INITIALIZER;
  EXPECT_EQ(umx_pub_publish(empty_pub, &msg), UMX_ERR_INVALID);

  umx_pub_t publication = UMX_PUB_INITIALIZER;
  EXPECT_EQ(umx_pub_create(&publication, UMX_ID(umx_test)), UMX_OK);
  ASSERT_NE(publication._handle, nullptr);

  EXPECT_EQ(umx_pub_publish(publication, nullptr), UMX_ERR_INVALID);

  EXPECT_EQ(umx_pub_publish_once(nullptr, &msg), UMX_ERR_INVALID);
  EXPECT_EQ(umx_pub_publish_once(UMX_ID(umx_test), nullptr), UMX_ERR_INVALID);

  umx_sub_t empty_sub = UMX_SUB_INITIALIZER;
  EXPECT_EQ(umx_sub_copy(empty_sub, &msg), UMX_ERR_INVALID);

  umx_sub_t subscription = UMX_SUB_INITIALIZER;
  EXPECT_EQ(umx_sub_create(&subscription, UMX_ID(umx_test)), UMX_OK);
  ASSERT_NE(subscription._handle, nullptr);

  EXPECT_EQ(umx_sub_copy(subscription, nullptr), UMX_ERR_INVALID);

  EXPECT_EQ(umx_sub_copy_once(nullptr, &msg), UMX_ERR_INVALID);
  EXPECT_EQ(umx_sub_copy_once(UMX_ID(umx_test), nullptr), UMX_ERR_INVALID);

  EXPECT_FALSE(umx_sub_check_update(empty_sub));

  EXPECT_FALSE(umx_exists(nullptr, 0));
  EXPECT_EQ(umx_group_count(nullptr), 0U);

  EXPECT_EQ(umx_get_topic_status(nullptr, 0, nullptr), UMX_ERR_INVALID);

  umx_sub_destroy(&subscription);
  umx_pub_destroy(&publication);
}

TEST_F(UnitTest, destroy_resets_handles_and_is_idempotent) {
  umx_pub_t publication = UMX_PUB_INITIALIZER;
  EXPECT_EQ(umx_pub_create(&publication, UMX_ID(umx_test)), UMX_OK);
  ASSERT_NE(publication._handle, nullptr);

  umx_pub_destroy(&publication);
  EXPECT_EQ(publication._handle, nullptr);

  // Repeated destroy is a safe no-op.
  umx_pub_destroy(&publication);
  EXPECT_EQ(publication._handle, nullptr);

  umx_sub_t subscription = UMX_SUB_INITIALIZER;
  EXPECT_EQ(umx_sub_create(&subscription, UMX_ID(umx_test)), UMX_OK);
  ASSERT_NE(subscription._handle, nullptr);

  umx_sub_destroy(&subscription);
  EXPECT_EQ(subscription._handle, nullptr);

  // Repeated destroy is a safe no-op.
  umx_sub_destroy(&subscription);
  EXPECT_EQ(subscription._handle, nullptr);
}

TEST_F(UnitTest, umx_ev_poll_rejects_invalid_arguments) {
  umx_sub_t subscription = UMX_SUB_INITIALIZER;
  EXPECT_EQ(umx_sub_create(&subscription, UMX_ID(umx_test)), UMX_OK);
  ASSERT_NE(subscription._handle, nullptr);
  umx_ev_source_t src = umx_sub_event_source(subscription);
  umx_ev_source_t ready[1] = {UMX_EV_SOURCE_INITIALIZER};

  EXPECT_EQ(umx_ev_add(nullptr, &src, 0), UMX_EV_ERR_INVALID);

  umx_ev_t fake_base = {reinterpret_cast<void *>(0x1)};
  EXPECT_EQ(umx_ev_add(&fake_base, nullptr, 0), UMX_EV_ERR_INVALID);

  EXPECT_EQ(umx_ev_remove(nullptr, &src), UMX_EV_ERR_INVALID);

  EXPECT_EQ(umx_ev_remove(&fake_base, nullptr), UMX_EV_ERR_INVALID);

  EXPECT_EQ(umx_ev_loop(nullptr, ready, 1, 0), UMX_EV_ERR_INVALID);

  umx_ev_t base = UMX_EV_INITIALIZER;
  umx_ev_create(&base);
  ASSERT_NE(base._handle, nullptr);

  EXPECT_EQ(umx_ev_loop(&base, nullptr, 1, 0), UMX_EV_ERR_INVALID);

  EXPECT_EQ(umx_ev_loop(&base, ready, 0, 0), UMX_EV_ERR_INVALID);

  EXPECT_EQ(umx_ev_loopbreak(nullptr), UMX_EV_ERR_INVALID);

  umx_ev_destroy(&base);
  umx_sub_destroy(&subscription);
}

TEST_F(UnitTest, single_topic) {
  umx_test_s t{};
  umx_test_s u{};
  umx_pub_t ptopic = UMX_PUB_INITIALIZER;

  t.val = 0;
  EXPECT_EQ(umx_pub_create_multi(&ptopic, UMX_ID(umx_test), nullptr), UMX_OK);

  ASSERT_NE(ptopic._handle, nullptr) << "advertise failed:" << errno;

  umx_pub_publish(ptopic, &t);

  umx_sub_t sfd = UMX_SUB_INITIALIZER;
  EXPECT_EQ(umx_sub_create_multi(&sfd, UMX_ID(umx_test), 0), UMX_OK);

  ASSERT_NE(sfd._handle, nullptr) << "subscribe failed: " << errno;

  u.val = 1;

  ASSERT_EQ(umx_sub_copy(sfd, &u), UMX_OK) << "copy(1) failed: " << errno;

  ASSERT_EQ(u.val, t.val) << "copy(1) mismatch";

  ASSERT_FALSE(umx_sub_check_update(sfd)) << "spurious updated flag";

  t.val = 2;

  ASSERT_EQ(umx_pub_publish(ptopic, &t), UMX_OK) << "publish failed";

  ASSERT_TRUE(umx_sub_check_update(sfd)) << "missing updated flag";
  ASSERT_EQ(umx_sub_copy(sfd, &u), UMX_OK) << "copy(2) failed: " << errno;

  ASSERT_EQ(u.val, t.val) << "copy(2) mismatch";

  // Publish twice
  ASSERT_EQ(umx_pub_publish(ptopic, &t), UMX_OK) << "publish failed";
  ASSERT_EQ(umx_pub_publish(ptopic, &t), UMX_OK) << "publish failed";

  ASSERT_TRUE(umx_sub_check_update(sfd)) << "missing updated flag";
  ASSERT_EQ(umx_sub_copy(sfd, &u), UMX_OK) << "copy failed";

  ASSERT_FALSE(umx_sub_check_update(sfd)) << "need to fail this time";
  ASSERT_EQ(umx_sub_copy(sfd, &u), UMX_OK) << "copy failed";

  umx_sub_destroy(&sfd);

  umx_pub_destroy(&ptopic);
}

TEST_F(UnitTest, once_pub_sub) {
  umx_test_s pub_data{};

  ASSERT_EQ(umx_pub_publish_once(UMX_ID(umx_test), &pub_data), UMX_OK)
      << "publish(1) failed: " << errno;

  umx_test_s sub_data{};
  sub_data.val = 1;

  ASSERT_EQ(umx_sub_copy_once(UMX_ID(umx_test), &sub_data), UMX_OK)
      << "copy(1) failed: " << errno;

  ASSERT_EQ(sub_data.val, pub_data.val) << "copy(1) mismatch";

  pub_data.val = 2;
  ASSERT_EQ(umx_pub_publish_once(UMX_ID(umx_test), &pub_data), UMX_OK)
      << "publish(2) failed" << errno;

  ASSERT_EQ(umx_sub_copy_once(UMX_ID(umx_test), &sub_data), UMX_OK)
      << "copy(2) failed: " << errno;

  ASSERT_EQ(sub_data.val, pub_data.val) << "copy(2) mismatch";
}

TEST_F(UnitTest, umx_copy_once_reads_latest_queued_sample) {
  umx_test_medium_s pub_data{};
  umx_pub_t publication = UMX_PUB_INITIALIZER;
  EXPECT_EQ(umx_pub_create(&publication, UMX_ID(umx_test_medium_queue)), UMX_OK);
  ASSERT_NE(publication._handle, nullptr) << "advertise failed: " << errno;

  const int queue_size = UMX_ID(umx_test_medium_queue)->queue_size;
  const int last_value = queue_size * 2 + 3;

  for (int value = 0; value <= last_value; ++value) {
    pub_data.val = value;
    ASSERT_EQ(umx_pub_publish(publication, &pub_data), UMX_OK) << "publish failed: " << errno;
  }

  umx_test_medium_s sub_data{};
  ASSERT_EQ(umx_sub_copy_once(UMX_ID(umx_test_medium_queue), &sub_data), UMX_OK) << "copy failed: " << errno;
  EXPECT_EQ(sub_data.val, last_value);

  umx_pub_destroy(&publication);
}

TEST_F(UnitTest, multi_topic) {
  umx_pub_t pfd[4] = {UMX_PUB_INITIALIZER, UMX_PUB_INITIALIZER,
                               UMX_PUB_INITIALIZER, UMX_PUB_INITIALIZER};

  /* this routine tests the multi-topic support */
  {
    umx_test_s pub_data{};
    umx_test_s sub_data{};

    unsigned instance0;
    EXPECT_EQ(umx_pub_create_multi(&pfd[0], UMX_ID(umx_multitest), &instance0), UMX_OK);

    unsigned instance1;
    EXPECT_EQ(umx_pub_create_multi(&pfd[1], UMX_ID(umx_multitest), &instance1), UMX_OK);

    ASSERT_EQ(instance0, 0) << "mult. id0: " << instance0;

    ASSERT_EQ(instance1, 1) << "mult. id1: " << instance1;

    pub_data.val = 103;

    ASSERT_EQ(umx_pub_publish(pfd[0], &pub_data), UMX_OK) << "mult. pub0 fail";

    pub_data.val = 203;

    ASSERT_EQ(umx_pub_publish(pfd[1], &pub_data), UMX_OK) << "mult. pub1 fail";

    /* subscribe to both topics and ensure valid data is received */
    umx_sub_t sfd0 = UMX_SUB_INITIALIZER;
    EXPECT_EQ(umx_sub_create_multi(&sfd0, UMX_ID(umx_multitest), 0), UMX_OK);

    ASSERT_EQ(umx_sub_copy(sfd0, &sub_data), UMX_OK) << "sub #0 copy failed: " << errno;

    ASSERT_EQ(sub_data.val, 103) << "sub #0 val. mismatch: " << sub_data.val;

    umx_sub_t sfd1 = UMX_SUB_INITIALIZER;
    EXPECT_EQ(umx_sub_create_multi(&sfd1, UMX_ID(umx_multitest), 1), UMX_OK);

    ASSERT_EQ(umx_sub_copy(sfd1, &sub_data), UMX_OK) << "sub #1 copy failed: " << errno;

    ASSERT_EQ(sub_data.val, 203) << "sub #1 val. mismatch: " << sub_data.val;

    latency_test<umx_test_s>(UMX_ID(umx_test));

    umx_sub_destroy(&sfd0);
    umx_sub_destroy(&sfd1);
  }
  {
    /* For these tests 0 and 1 instances are taken from before, therefore
     * continue with 2 and 3. */

    // try multi-topic support subscribing before publishing

    /* Subscribe first and advertise afterwards. */
    umx_sub_t sfd2 = UMX_SUB_INITIALIZER;
    EXPECT_EQ(umx_sub_create_multi(&sfd2, UMX_ID(umx_multitest), 2), UMX_OK);

    ASSERT_NE(sfd2._handle, nullptr) << "errno: " << errno;

    umx_test_s pub_data{};
    umx_test_s sub_data{};

    pub_data.val = 0;

    unsigned int instance2;
    EXPECT_EQ(umx_pub_create_multi(&pfd[2], UMX_ID(umx_multitest), &instance2), UMX_OK);
    ASSERT_EQ(instance2, 2) << "mult. id2: " << instance2;

    unsigned int instance3;
    EXPECT_EQ(umx_pub_create_multi(&pfd[3], UMX_ID(umx_multitest), &instance3), UMX_OK);
    ASSERT_EQ(instance3, 3) << "mult. id3: " << instance3;

    pub_data.val = 204;
    ASSERT_EQ(umx_pub_publish(pfd[2], &pub_data), UMX_OK) << "mult. pub0 fail";

    pub_data.val = 304;
    ASSERT_EQ(umx_pub_publish(pfd[3], &pub_data), UMX_OK) << "mult. pub1 fail";

    ASSERT_EQ(umx_sub_copy(sfd2, &sub_data), UMX_OK) << "sub #2 copy failed: " << errno;
    umx_sub_destroy(&sfd2);

    ASSERT_EQ(sub_data.val, 204) << "sub #3 val. mismatch: " << sub_data.val;

    umx_sub_t sfd3 = UMX_SUB_INITIALIZER;
    EXPECT_EQ(umx_sub_create_multi(&sfd3, UMX_ID(umx_multitest), 3), UMX_OK);
    ASSERT_EQ(umx_sub_copy(sfd3, &sub_data), UMX_OK) << "sub #3 copy failed: " << errno;
    umx_sub_destroy(&sfd3);

    ASSERT_EQ(sub_data.val, 304) << "sub #3 val. mismatch: " << sub_data.val;
  }

  // we still have the advertisements from the previous test_multi calls.
  for (auto &i : pfd) {
    umx_pub_destroy(&i);
  }
}

TEST_F(UnitTest, multi_topic2_queue_simulation) {
  // test: first subscribe, then advertise

  std::atomic_bool thread_should_exit{false};
  const int num_instances = 3;
  umx_sub_t umx_data_fd[3] = {UMX_SUB_INITIALIZER, UMX_SUB_INITIALIZER,
                                        UMX_SUB_INITIALIZER};
  int umx_data_next = 0;

  for (unsigned i = 0; i < num_instances; ++i) {
    umx_sub_create_multi(&umx_data_fd[i], UMX_ID(umx_test_medium_multi), i);
  }

  std::thread pub_test_multi2_main([&]() {
    int data_next_idx = 0;
    const int num_instances = 3;
    umx_pub_t umx_pub[3] = {UMX_PUB_INITIALIZER, UMX_PUB_INITIALIZER,
                                     UMX_PUB_INITIALIZER};
    umx_test_medium_s data_topic{};

    for (unsigned i = 0; i < num_instances; ++i) {
      unsigned idx = i;
      umx_pub_create_multi(&umx_pub[i], UMX_ID(umx_test_medium_multi), &idx);

      if (idx != i) {
        thread_should_exit = true;
        UMX_ERROR("Got wrong instance! should be: %i, but is %i", i, idx);
        return -1;
      }
    }

    usleep(100 * 1000);

    int message_counter = 0;
    int num_messages = 50 * num_instances;

    while (message_counter++ < num_messages) {
      usleep(2);  // make sure the timestamps are different
      auto &pub = umx_pub[data_next_idx];

      data_topic.timestamp = umx_absolute_time_us();
      data_topic.val = data_next_idx;

      umx_pub_publish(pub, &data_topic);

      data_next_idx = (data_next_idx + 1) % num_instances;

      if (data_next_idx == 0) {
        usleep(50 * 1000);
      }
    }

    usleep(100 * 1000);
    thread_should_exit = true;

    for (auto &i : umx_pub) {
      umx_pub_destroy(&i);
    }
    return 0;
  });

  umx_abstime_us last_time = 0;

  while (!thread_should_exit.load()) {
    usleep(1000);

    auto &umx_data_cur_fd = umx_data_fd[umx_data_next];

    if (umx_sub_check_update(umx_data_cur_fd)) {
      umx_test_medium_s msg{};
      umx_sub_copy(umx_data_cur_fd, &msg);

      if (last_time != 0) {
        ASSERT_LT(last_time, msg.timestamp) << "Timestamp not increasing!";
      }
      last_time = msg.timestamp;

      umx_data_next = (umx_data_next + 1) % num_instances;
    }
  }

  pub_test_multi2_main.join();

  for (auto &i : umx_data_fd) {
    umx_sub_destroy(&i);
  }
}  // namespace UmxTest

TEST_F(UnitTest, queue) {
  umx_test_medium_s pub_data{};
  umx_test_medium_s sub_data{};
  umx_pub_t ptopic = UMX_PUB_INITIALIZER;

  umx_sub_t sfd = UMX_SUB_INITIALIZER;
  EXPECT_EQ(umx_sub_create(&sfd, UMX_ID(umx_test_medium_queue)), UMX_OK);

  ASSERT_NE(sfd._handle, nullptr) << "subscribe failed: " << errno;

  while (umx_sub_check_update(sfd)) {
    ASSERT_EQ(umx_sub_copy(sfd, &sub_data), UMX_OK) << "drain stale sample failed: " << errno;
  }

  const int queue_size = UMX_ID(umx_test_medium_queue)->queue_size;
  pub_data.val = 0;
  EXPECT_EQ(umx_pub_create(&ptopic, UMX_ID(umx_test_medium_queue)), UMX_OK);
  ASSERT_NE(ptopic._handle, nullptr) << "advertise failed: " << errno;

  umx_pub_publish(ptopic, &pub_data);

  ASSERT_TRUE(umx_sub_check_update(sfd)) << "update flag not set";

  ASSERT_EQ(umx_sub_copy(sfd, &sub_data), UMX_OK) << "copy(1) failed: " << errno;

  ASSERT_EQ(sub_data.val, pub_data.val) << "copy(1) mismatch";

  ASSERT_FALSE(umx_sub_check_update(sfd)) << "spurious updated flag";

  // no messages in the queue anymore

  //  Testing to write some elements...

  for (int i = 0; i < queue_size - 2; ++i) {
    pub_data.val = i;
    umx_pub_publish(ptopic, &pub_data);
  }

  for (int i = 0; i < queue_size - 2; ++i) {
    ASSERT_TRUE(umx_sub_check_update(sfd)) << "update flag not set, element " << i;
    umx_sub_copy(sfd, &sub_data);
    ASSERT_EQ(sub_data.val, i) << "got wrong element from the queue (got"
                               << sub_data.val << "should be" << i << ")";
  }

  ASSERT_FALSE(umx_sub_check_update(sfd))
      << "update flag set, element " << queue_size;

  //  Testing overflow...
  int overflow_by = 3;

  for (int i = 0; i < queue_size + overflow_by; ++i) {
    pub_data.val = i;
    umx_pub_publish(ptopic, &pub_data);
  }

  for (int i = 0; i < queue_size; ++i) {
    ASSERT_TRUE(umx_sub_check_update(sfd)) << "update flag not set, element " << i;
    umx_sub_copy(sfd, &sub_data);
    ASSERT_EQ(sub_data.val, i + overflow_by)
        << "got wrong element from the queue (got " << sub_data.val
        << "should be" << i + overflow_by << ")";
  }

  ASSERT_FALSE(umx_sub_check_update(sfd))
      << "update flag set, element " << queue_size;

  //  Testing underflow...

  for (int i = 0; i < queue_size; ++i) {
    ASSERT_FALSE(umx_sub_check_update(sfd)) << "update flag set, element " << i;
    umx_sub_copy(sfd, &sub_data);
    ASSERT_EQ(sub_data.val, queue_size + overflow_by - 1)
        << "got wrong element from the queue (got " << sub_data.val
        << ", should be " << queue_size + overflow_by - 1 << ")";
  }

  pub_data.val = 943;
  umx_pub_publish(ptopic, &pub_data);
  ASSERT_TRUE(umx_sub_check_update(sfd)) << "update flag not set, element " << -1;

  umx_sub_copy(sfd, &sub_data);
  ASSERT_EQ(sub_data.val, pub_data.val)
      << "got wrong element from the queue (got " << sub_data.val
      << ", should be " << pub_data.val << ")";

  umx_pub_destroy(&ptopic);
  umx_sub_destroy(&sfd);
}

TEST_F(UnitTest, wrap_around) {
  umx_test_medium_s pub_data{};
  umx_test_medium_s sub_data{};
  umx_pub_t ptopic = UMX_PUB_INITIALIZER;

  umx_sub_t sfd = UMX_SUB_INITIALIZER;
  EXPECT_EQ(umx_sub_create(&sfd, UMX_ID(umx_test_medium_wrap_around)), UMX_OK);

  ASSERT_NE(sfd._handle, nullptr) << "subscribe failed: " << errno;

  const int queue_size = 16;
  pub_data.val = 0;
  EXPECT_EQ(umx_pub_create(&ptopic, UMX_ID(umx_test_medium_wrap_around)), UMX_OK);
  ASSERT_NE(ptopic._handle, nullptr) << "advertise failed: " << errno;
  umx_pub_publish(ptopic, &pub_data);

  // Set generation to the location where wrap-around is about to be
  {
    auto node = umx::DeviceMaster::get_instance().GetDeviceNode(
        *UMX_ID(umx_test_medium_wrap_around), 0);
    ASSERT_NE(node, nullptr);
    set_generation(*node, unsigned(-(queue_size / 2)));

    // Refresh the subscriber's generation
    for (int i = 0; i < queue_size; i++) {
      if (!umx_sub_check_update(sfd)) {
        break;
      }
      umx_sub_copy(sfd, &sub_data);
    }
  }

  umx_pub_publish(ptopic, &pub_data);

  ASSERT_TRUE(umx_sub_check_update(sfd)) << "update flag not set";

  ASSERT_EQ(umx_sub_copy(sfd, &sub_data), UMX_OK) << "copy(1) failed: " << errno;

  ASSERT_EQ(sub_data.val, pub_data.val) << "copy(1) mismatch";

  ASSERT_FALSE(umx_sub_check_update(sfd)) << "spurious updated flag";

  // no messages in the queue anymore

  //  Testing to write some elements...

  for (int i = 0; i < queue_size - 2; ++i) {
    pub_data.val = i;
    umx_pub_publish(ptopic, &pub_data);
  }

  for (int i = 0; i < queue_size - 2; ++i) {
    ASSERT_TRUE(umx_sub_check_update(sfd)) << "update flag not set, element " << i;
    umx_sub_copy(sfd, &sub_data);
    ASSERT_EQ(sub_data.val, i) << "got wrong element from the queue (got"
                               << sub_data.val << "should be" << i << ")";
  }

  ASSERT_FALSE(umx_sub_check_update(sfd))
      << "update flag set, element " << queue_size;

  //  Testing overflow...
  int overflow_by = 3;

  for (int i = 0; i < queue_size + overflow_by; ++i) {
    pub_data.val = i;
    umx_pub_publish(ptopic, &pub_data);
  }

  for (int i = 0; i < queue_size; ++i) {
    ASSERT_TRUE(umx_sub_check_update(sfd)) << "update flag not set, element " << i;
    umx_sub_copy(sfd, &sub_data);
    ASSERT_EQ(sub_data.val, i + overflow_by)
        << "got wrong element from the queue (got " << sub_data.val
        << "should be" << i + overflow_by << ")";
  }

  ASSERT_FALSE(umx_sub_check_update(sfd))
      << "update flag set, element " << queue_size;

  //  Testing underflow...

  for (int i = 0; i < queue_size; ++i) {
    ASSERT_FALSE(umx_sub_check_update(sfd)) << "update flag set, element " << i;
    umx_sub_copy(sfd, &sub_data);
    ASSERT_EQ(sub_data.val, queue_size + overflow_by - 1)
        << "got wrong element from the queue (got " << sub_data.val
        << ", should be " << queue_size + overflow_by - 1 << ")";
  }

  pub_data.val = 943;
  umx_pub_publish(ptopic, &pub_data);
  ASSERT_TRUE(umx_sub_check_update(sfd)) << "update flag not set, element " << -1;

  umx_sub_copy(sfd, &sub_data);
  ASSERT_EQ(sub_data.val, pub_data.val)
      << "got wrong element from the queue (got " << sub_data.val
      << ", should be " << pub_data.val << ")";

  umx_pub_destroy(&ptopic);
  umx_sub_destroy(&sfd);
}

TEST_F(UnitTest, queue_poll_notify) {
  umx_test_medium_s t{};
  std::atomic<int> num_messages_sent{0};
  std::atomic_bool thread_should_exit{false};

  umx_sub_t sfd = UMX_SUB_INITIALIZER;
  EXPECT_EQ(umx_sub_create(&sfd, UMX_ID(umx_test_queue_poll)), UMX_OK);
  ASSERT_NE(sfd._handle, nullptr)
      << "subscribe failed: " << errno;

  std::thread test_queue_thread{[&]() {
    umx_test_medium_s pub_data{};
    umx_pub_t ptopic = UMX_PUB_INITIALIZER;
    const int queue_size = UMX_ID(umx_test_queue_poll)->queue_size;
    EXPECT_EQ(umx_pub_create(&ptopic, UMX_ID(umx_test_queue_poll)), UMX_OK);
    if (ptopic._handle == nullptr) {
      thread_should_exit = true;
    }
    ASSERT_NE(ptopic._handle, nullptr) << "advertise failed: " << errno;

    int message_counter = 0;
    int num_messages = 20 * queue_size;

    while (message_counter < num_messages) {
      // simulate burst
      int burst_counter = 0;

      while (burst_counter++ <
             queue_size / 2 + 7) {  // make interval non-boundary aligned
        umx_pub_publish(ptopic, &pub_data);
        ++pub_data.val;
      }

      message_counter += burst_counter;
      usleep(20 * 1000);  // give subscriber a chance to catch up
    }

    num_messages_sent = pub_data.val;
    usleep(100 * 1000);
    thread_should_exit = true;
    umx_pub_destroy(&ptopic);
  }};

  int next_expected_val = 0;
  umx_ev_t poll = UMX_EV_INITIALIZER;
  umx_ev_create(&poll);
  ASSERT_NE(poll._handle, nullptr);
  umx_ev_source_t src = umx_sub_event_source(sfd);
  ASSERT_NE(src._handle, nullptr);
  ASSERT_EQ(umx_ev_add(&poll, &src, 0), 0);

  while (!thread_should_exit.load()) {
    umx_ev_source_t ready[1] = {UMX_EV_SOURCE_INITIALIZER};
    int poll_ret = umx_ev_loop(&poll, ready, 1, 500);
    ASSERT_GE(poll_ret, 0) << "poll error (" << poll_ret << "," << errno << ")";

    if (thread_should_exit.load()) {
      break;
    }

    ASSERT_NE(poll_ret, 0) << "poll timeout";

    if (poll_ret > 0 && ready[0]._handle == src._handle) {
      umx_sub_copy(sfd, &t);
      ASSERT_EQ(next_expected_val, t.val) << "copy mismatch";
      ++next_expected_val;
    }
  }

  ASSERT_EQ(umx_ev_remove(&poll, &src), 0);
  umx_ev_destroy(&poll);
  test_queue_thread.join();

  umx_sub_destroy(&sfd);

  ASSERT_EQ(num_messages_sent.load(), next_expected_val)
      << "number of sent and received messages mismatch";
}

TEST_F(UnitTest, poll_timeout_semantics) {
  umx_sub_t sub = UMX_SUB_INITIALIZER;
  EXPECT_EQ(umx_sub_create(&sub, UMX_ID(umx_test)), UMX_OK);
  ASSERT_NE(sub._handle, nullptr);

  // Drain any pre-existing updates from other test cases.
  umx_test_s drain{};
  for (int i = 0; i < 8 && umx_sub_check_update(sub); ++i) {
    ASSERT_EQ(umx_sub_copy(sub, &drain), UMX_OK);
  }

  umx_ev_t poll = UMX_EV_INITIALIZER;
  umx_ev_create(&poll);
  ASSERT_NE(poll._handle, nullptr);
  umx_ev_source_t src = umx_sub_event_source(sub);
  ASSERT_NE(src._handle, nullptr);
  ASSERT_EQ(umx_ev_add(&poll, &src, 0), 0);

  umx_ev_source_t ready[1] = {UMX_EV_SOURCE_INITIALIZER};

  const auto zero_start = std::chrono::steady_clock::now();
  EXPECT_EQ(umx_ev_loop(&poll, ready, 1, 0), 0);
  const auto zero_elapsed_ms =
      std::chrono::duration_cast<std::chrono::milliseconds>(
          std::chrono::steady_clock::now() - zero_start)
          .count();
  EXPECT_LT(zero_elapsed_ms, 20);

  umx_pub_t pub = UMX_PUB_INITIALIZER;
  EXPECT_EQ(umx_pub_create(&pub, UMX_ID(umx_test)), UMX_OK);
  ASSERT_NE(pub._handle, nullptr);

  std::thread publisher([&]() {
    std::this_thread::sleep_for(std::chrono::milliseconds(40));
    umx_test_s msg{};
    msg.val = 999;
    EXPECT_EQ(umx_pub_publish(pub, &msg), UMX_OK);
  });

  const auto neg_start = std::chrono::steady_clock::now();
  EXPECT_EQ(umx_ev_loop(&poll, ready, 1, -5), 1);
  const auto neg_elapsed_ms =
      std::chrono::duration_cast<std::chrono::milliseconds>(
          std::chrono::steady_clock::now() - neg_start)
          .count();
  EXPECT_GE(neg_elapsed_ms, 25);
  EXPECT_EQ(ready[0]._handle, src._handle);

  publisher.join();
  ASSERT_EQ(umx_ev_remove(&poll, &src), 0);
  umx_ev_destroy(&poll);
  umx_pub_destroy(&pub);
  umx_sub_destroy(&sub);
}

TEST_F(UnitTest, concurrent_publish_copy_with_multiple_handles) {
  constexpr int kPublisherCount = 2;
  constexpr int kSubscriberCount = 3;
  constexpr int kMessagesPerPublisher = 200;

  umx_pub_t publications[kPublisherCount] = {};
  for (auto &publication : publications) {
    EXPECT_EQ(umx_pub_create(&publication, UMX_ID(umx_test_medium)), UMX_OK);
    ASSERT_NE(publication._handle, nullptr);
  }

  umx_sub_t subscriptions[kSubscriberCount] = {};
  for (auto &subscription : subscriptions) {
    EXPECT_EQ(umx_sub_create(&subscription, UMX_ID(umx_test_medium)), UMX_OK);
    ASSERT_NE(subscription._handle, nullptr);
  }

  std::atomic<int> total_published{0};
  std::atomic<int> total_copied{0};
  std::atomic_bool publishers_done{false};
  std::vector<std::thread> publishers;
  std::vector<std::thread> subscribers;

  for (int publisher_index = 0; publisher_index < kPublisherCount;
       ++publisher_index) {
    publishers.emplace_back([&, publisher_index]() {
      umx_test_medium_s msg{};
      for (int message_index = 0; message_index < kMessagesPerPublisher;
           ++message_index) {
        msg.timestamp = umx_absolute_time_us();
        msg.val = publisher_index * kMessagesPerPublisher + message_index;
        EXPECT_EQ(umx_pub_publish(publications[publisher_index], &msg), UMX_OK);
        total_published.fetch_add(1, std::memory_order_relaxed);
        std::this_thread::yield();
      }
    });
  }

  for (auto &subscription : subscriptions) {
    subscribers.emplace_back([&, subscription_ptr = &subscription]() {
      umx_test_medium_s msg{};
      while (!publishers_done.load(std::memory_order_acquire) ||
             umx_sub_check_update(*subscription_ptr)) {
        if (umx_sub_check_update(*subscription_ptr)) {
          EXPECT_EQ(umx_sub_copy(*subscription_ptr, &msg), UMX_OK);
          total_copied.fetch_add(1, std::memory_order_relaxed);
        } else {
          std::this_thread::yield();
        }
      }
    });
  }

  for (auto &publisher : publishers) {
    publisher.join();
  }
  publishers_done.store(true, std::memory_order_release);

  for (auto &subscriber : subscribers) {
    subscriber.join();
  }

  EXPECT_EQ(total_published.load(), kPublisherCount * kMessagesPerPublisher);
  EXPECT_GT(total_copied.load(), 0);

  for (auto &subscription : subscriptions) {
    umx_sub_destroy(&subscription);
  }
  for (auto &publication : publications) {
    umx_pub_destroy(&publication);
  }
}

TEST_F(UnitTest, subscription_interval_boundary_conditions) {
  // Test with interval = 0 (should always update)
  umx::SubscriptionInterval<umx::msg::umx_test> sub0(0, 0);
  umx_pub_t pub = UMX_PUB_INITIALIZER;
  EXPECT_EQ(umx_pub_create(&pub, UMX_ID(umx_test)), UMX_OK);
  ASSERT_NE(pub._handle, nullptr);

  umx_test_s data{};
  data.val = 1;
  ASSERT_EQ(umx_pub_publish(pub, &data), UMX_OK);
  EXPECT_TRUE(sub0.Updated());

  // Test with very large interval (should throttle)
  umx::SubscriptionInterval<umx::msg::umx_test> sub_large(1000000, 0);  // 1 second
  data.val = 2;
  ASSERT_EQ(umx_pub_publish(pub, &data), UMX_OK);
  // May or may not update depending on timing, but should not crash

  umx_pub_destroy(&pub);
}

TEST_F(UnitTest, topic_status_counter_saturation) {
  constexpr int kManyHandles = 300;
  constexpr uint16_t kMaxTrackedHandles = 127;

  // Capture counts before creating handles
  umx_status before{};
  ASSERT_EQ(umx_get_topic_status(UMX_ID(umx_test), 0, &before), UMX_OK);

  std::vector<umx_pub_t> pubs(kManyHandles, UMX_PUB_INITIALIZER);
  for (int i = 0; i < kManyHandles; ++i) {
    EXPECT_EQ(umx_pub_create(&pubs[i], UMX_ID(umx_test)), UMX_OK);
    ASSERT_NE(pubs[i]._handle, nullptr);
  }

  std::vector<umx_sub_t> subs(kManyHandles, UMX_SUB_INITIALIZER);
  for (int i = 0; i < kManyHandles; ++i) {
    EXPECT_EQ(umx_sub_create(&subs[i], UMX_ID(umx_test)), UMX_OK);
    ASSERT_NE(subs[i]._handle, nullptr);
  }

  umx_status after{};
  ASSERT_EQ(umx_get_topic_status(UMX_ID(umx_test), 0, &after), UMX_OK);

  // Counters should saturate at 127, not overflow
  EXPECT_LE(after.publisher_count, kMaxTrackedHandles);
  EXPECT_LE(after.subscriber_count, kMaxTrackedHandles);
  // If not already saturated before, we should hit the cap now
  if (before.publisher_count < kMaxTrackedHandles) {
    EXPECT_EQ(after.publisher_count, kMaxTrackedHandles);
  }
  if (before.subscriber_count < kMaxTrackedHandles) {
    EXPECT_EQ(after.subscriber_count, kMaxTrackedHandles);
  }

  for (auto &sub : subs) {
    umx_sub_destroy(&sub);
  }
  for (auto &pub : pubs) {
    umx_pub_destroy(&pub);
  }
}

TEST_F(UnitTest, umx_exists_returns_true_after_publish) {
  umx_pub_t pub = UMX_PUB_INITIALIZER;
  EXPECT_EQ(umx_pub_create(&pub, UMX_ID(umx_test)), UMX_OK);
  ASSERT_NE(pub._handle, nullptr);

  umx_test_s data{};
  data.val = 42;
  ASSERT_EQ(umx_pub_publish(pub, &data), UMX_OK);

  // Topic exists because there is an active publisher
  EXPECT_TRUE(umx_exists(UMX_ID(umx_test), 0));

  umx_pub_destroy(&pub);

  // After destroying the publisher, publisher_count drops to 0
  EXPECT_FALSE(umx_exists(UMX_ID(umx_test), 0));
}

TEST_F(UnitTest, umx_group_count_reports_correct_count) {
  umx_pub_t pubs[3] = {UMX_PUB_INITIALIZER, UMX_PUB_INITIALIZER,
                                UMX_PUB_INITIALIZER};
  unsigned instances[3]{};

  for (int i = 0; i < 3; ++i) {
    EXPECT_EQ(umx_pub_create_multi(&pubs[i], UMX_ID(umx_test_medium), &instances[i]), UMX_OK);
    EXPECT_EQ(instances[i], i);
  }

  EXPECT_EQ(umx_group_count(UMX_ID(umx_test_medium)), 3U);

  // Destroy one publisher
  umx_pub_destroy(&pubs[0]);
  EXPECT_EQ(umx_group_count(UMX_ID(umx_test_medium)), 2U);

  // Destroy remaining publishers
  umx_pub_destroy(&pubs[1]);
  umx_pub_destroy(&pubs[2]);
  EXPECT_EQ(umx_group_count(UMX_ID(umx_test_medium)), 0U);
}

TEST_F(UnitTest, umx_get_topic_status_reports_fields) {
  umx_pub_t pub = UMX_PUB_INITIALIZER;
  EXPECT_EQ(umx_pub_create(&pub, UMX_ID(umx_test)), UMX_OK);
  ASSERT_NE(pub._handle, nullptr);

  umx_sub_t sub = UMX_SUB_INITIALIZER;
  EXPECT_EQ(umx_sub_create(&sub, UMX_ID(umx_test)), UMX_OK);
  ASSERT_NE(sub._handle, nullptr);

  umx_test_s data{};
  data.val = 77;
  ASSERT_EQ(umx_pub_publish(pub, &data), UMX_OK);

  umx_status status{};
  ASSERT_EQ(umx_get_topic_status(UMX_ID(umx_test), 0, &status), UMX_OK);
  EXPECT_GE(status.publisher_count, 1);
  EXPECT_GE(status.subscriber_count, 1);
  EXPECT_GT(status.queue_size, 0);

  // Non-existent instance should return UMX_ERR_NO_ENTRY
  umx_status status2{};
  EXPECT_EQ(umx_get_topic_status(UMX_ID(umx_test), 3, &status2), UMX_ERR_NO_ENTRY);

  umx_sub_destroy(&sub);
  umx_pub_destroy(&pub);
}

TEST_F(UnitTest, publication_multi_wrapper_publishes_and_reports_instance) {
  // --- PublicationMultiData with embedded message storage ---
  umx::PublicationMultiData<umx::msg::umx_test_medium> pub_data;
  pub_data.data().val = 42;
  ASSERT_EQ(pub_data.Publish(), UMX_OK);
  ASSERT_LE(pub_data.instance(), UMX_MULTI_MAX_INSTANCES - 1);

  // Subscribe to the same instance and verify end-to-end delivery.
  umx_sub_t sub_data = UMX_SUB_INITIALIZER;
  ASSERT_EQ(umx_sub_create_multi(&sub_data, UMX_ID(umx_test_medium),
                                        pub_data.instance()),
            UMX_OK);
  ASSERT_NE(sub_data._handle, nullptr);

  // Drain the initial publish so the next publish is a fresh update.
  umx_test_medium_s recv{};
  if (umx_sub_check_update(sub_data)) {
    ASSERT_EQ(umx_sub_copy(sub_data, &recv), UMX_OK);
  }

  pub_data.data().val = 4242;
  ASSERT_EQ(pub_data.Publish(), UMX_OK);
  ASSERT_TRUE(umx_sub_check_update(sub_data));
  ASSERT_EQ(umx_sub_copy(sub_data, &recv), UMX_OK);
  EXPECT_EQ(recv.val, 4242);
  umx_sub_destroy(&sub_data);

  // --- PublicationMulti without embedded data (external data) ---
  umx::PublicationMulti<umx::msg::umx_test_medium> pub_ext;
  umx_test_medium_s ext{};
  ext.val = 99;
  ASSERT_EQ(pub_ext.Publish(ext), UMX_OK);
  ASSERT_LE(pub_ext.instance(), UMX_MULTI_MAX_INSTANCES - 1);

  umx_sub_t sub_ext = UMX_SUB_INITIALIZER;
  ASSERT_EQ(umx_sub_create_multi(&sub_ext, UMX_ID(umx_test_medium),
                                        pub_ext.instance()),
            UMX_OK);
  ASSERT_NE(sub_ext._handle, nullptr);

  // Drain the initial publish.
  if (umx_sub_check_update(sub_ext)) {
    ASSERT_EQ(umx_sub_copy(sub_ext, &recv), UMX_OK);
  }

  ext.val = 9999;
  ASSERT_EQ(pub_ext.Publish(ext), UMX_OK);
  ASSERT_TRUE(umx_sub_check_update(sub_ext));
  ASSERT_EQ(umx_sub_copy(sub_ext, &recv), UMX_OK);
  EXPECT_EQ(recv.val, 9999);
  umx_sub_destroy(&sub_ext);
}

TEST_F(UnitTest, subscription_interval_throttle_behavior) {
  umx::SubscriptionInterval<umx::msg::umx_test> sub(100000, 0);  // 100ms interval

  umx_pub_t pub = UMX_PUB_INITIALIZER;
  EXPECT_EQ(umx_pub_create(&pub, UMX_ID(umx_test)), UMX_OK);
  ASSERT_NE(pub._handle, nullptr);

  umx_test_s data{};
  umx_test_s dst{};

  // First publish and update (last_update_ = 0, so interval check passes)
  data.val = 55;
  ASSERT_EQ(umx_pub_publish(pub, &data), UMX_OK);
  EXPECT_TRUE(sub.Updated());
  EXPECT_TRUE(sub.Update(&dst));
  EXPECT_EQ(dst.val, 55);

  // After first Update with last_update_=0, CalculateNextUpdateTime sets
  // last_update_ to (now - interval), so the next Updated() still passes.
  // Consume this update as well to properly anchor last_update_.
  data.val = 56;
  ASSERT_EQ(umx_pub_publish(pub, &data), UMX_OK);
  EXPECT_TRUE(sub.Updated());
  EXPECT_TRUE(sub.Update(&dst));
  EXPECT_EQ(dst.val, 56);

  // Now last_update_ is anchored to the second Update time.
  // Publish new data but throttle should prevent immediate update.
  data.val = 57;
  ASSERT_EQ(umx_pub_publish(pub, &data), UMX_OK);
  EXPECT_FALSE(sub.Updated());

  // After sleeping past the interval, Updated() should return true
  usleep(110 * 1000);  // 110ms > 100ms interval
  EXPECT_TRUE(sub.Updated());

  // And Update should now succeed with the new value
  EXPECT_TRUE(sub.Update(&dst));
  EXPECT_EQ(dst.val, 57);

  umx_pub_destroy(&pub);
}

TEST_F(UnitTest, subscription_interval_runtime_change) {
  umx::SubscriptionInterval<umx::msg::umx_test> sub(1000000, 0);  // 1s interval

  umx_pub_t pub = UMX_PUB_INITIALIZER;
  EXPECT_EQ(umx_pub_create(&pub, UMX_ID(umx_test)), UMX_OK);
  ASSERT_NE(pub._handle, nullptr);

  umx_test_s data{};
  umx_test_s dst{};

  // First publish and update (last_update_ = 0)
  data.val = 1;
  ASSERT_EQ(umx_pub_publish(pub, &data), UMX_OK);
  EXPECT_TRUE(sub.Updated());
  EXPECT_TRUE(sub.Update(&dst));
  EXPECT_EQ(dst.val, 1);

  // Second publish and update (still passes due to CalculateNextUpdateTime
  // starting from last_update_=0; anchors last_update_ properly).
  data.val = 2;
  ASSERT_EQ(umx_pub_publish(pub, &data), UMX_OK);
  EXPECT_TRUE(sub.Updated());
  EXPECT_TRUE(sub.Update(&dst));
  EXPECT_EQ(dst.val, 2);

  // Publish new data but 1s interval should now throttle
  data.val = 3;
  ASSERT_EQ(umx_pub_publish(pub, &data), UMX_OK);
  EXPECT_FALSE(sub.Updated());

  // Disable throttling at runtime
  sub.set_interval_us(0);
  EXPECT_TRUE(sub.Updated());

  umx_pub_destroy(&pub);
}

TEST_F(UnitTest, publish_once_without_subscribers) {
  umx_test_s data{};
  data.val = 88;

  // Publish without any subscribers - should still succeed
  EXPECT_EQ(umx_pub_publish_once(UMX_ID(umx_test), &data), UMX_OK);

  // Create a subscriber
  umx_sub_t sub = UMX_SUB_INITIALIZER;
  EXPECT_EQ(umx_sub_create(&sub, UMX_ID(umx_test)), UMX_OK);
  ASSERT_NE(sub._handle, nullptr);

  // copy_once should retrieve the published data
  umx_test_s buffer{};
  EXPECT_EQ(umx_sub_copy_once(UMX_ID(umx_test), &buffer), UMX_OK);
  EXPECT_EQ(buffer.val, 88);

  umx_sub_destroy(&sub);
}

TEST_F(UnitTest, copy_once_on_never_published_topic) {
  static const struct umx_metadata never_published_topic = {
      "umx_never_published_test", sizeof(umx_test_large_s), 0, "", 1, UMX_DURABILITY_DURABLE, 0, 0, {}};
  umx_test_large_s buffer{};
  buffer.val = 12345;  // Set non-zero to detect if overwritten

  // Call copy_once on a topic that has never been published.
  // Should not crash. Returns UMX_ERR_NO_ENTRY since no data has been published.
  umx_err result = umx_sub_copy_once(&never_published_topic, &buffer);
  EXPECT_EQ(result, UMX_ERR_NO_ENTRY);
}

TEST_F(UnitTest, umx_strerror_and_no_entry_semantics) {
  EXPECT_STREQ(umx_strerror(UMX_OK), "OK");
  EXPECT_NE(umx_strerror(UMX_ERR_INVALID), nullptr);
  EXPECT_NE(umx_strerror(UMX_ERR_NO_MEM), nullptr);
  EXPECT_NE(umx_strerror(UMX_ERR_BUSY), nullptr);
  EXPECT_NE(umx_strerror(UMX_ERR_EXIST), nullptr);
  EXPECT_NE(umx_strerror(UMX_ERR_NO_ENTRY), nullptr);
  EXPECT_STREQ(umx_strerror(static_cast<umx_err>(-99)), "Unknown error");

  static const struct umx_metadata empty_topic = {
      "umx_empty_copy_test", sizeof(umx_test_s), 0, "", 1, UMX_DURABILITY_DURABLE, 0, 0, {}};
  umx_sub_t sub = UMX_SUB_INITIALIZER;
  ASSERT_EQ(umx_sub_create(&sub, &empty_topic), UMX_OK);
  umx_test_s buf{};
  EXPECT_EQ(umx_sub_copy(sub, &buf), UMX_ERR_NO_ENTRY);
  umx_sub_destroy(&sub);
}

TEST_F(UnitTest, volatile_topic_skips_historical_samples_and_rejects_copy_once) {
  static const struct umx_metadata volatile_topic = {
      "umx_volatile_test", sizeof(umx_test_s), 0, "", 4, UMX_DURABILITY_VOLATILE, 0, 0, {}};

  umx_pub_t pub = UMX_PUB_INITIALIZER;
  ASSERT_EQ(umx_pub_create(&pub, &volatile_topic), UMX_OK);

  // Publish before any subscriber exists.
  umx_test_s sent{};
  sent.val = 100;
  ASSERT_EQ(umx_pub_publish(pub, &sent), UMX_OK);

  // copy_once on a volatile topic must return UMX_ERR_NO_ENTRY.
  umx_test_s recv{};
  recv.val = -1;
  EXPECT_EQ(umx_sub_copy_once(&volatile_topic, &recv), UMX_ERR_NO_ENTRY);
  EXPECT_EQ(recv.val, -1);

  // Late subscriber must NOT see historical publication as an update.
  umx_sub_t sub = UMX_SUB_INITIALIZER;
  ASSERT_EQ(umx_sub_create(&sub, &volatile_topic), UMX_OK);
  EXPECT_FALSE(umx_sub_check_update(sub));

  // New publication after subscribing must be visible and delivered.
  sent.val = 200;
  ASSERT_EQ(umx_pub_publish(pub, &sent), UMX_OK);
  EXPECT_TRUE(umx_sub_check_update(sub));
  ASSERT_EQ(umx_sub_copy(sub, &recv), UMX_OK);
  EXPECT_EQ(recv.val, 200);
  EXPECT_FALSE(umx_sub_check_update(sub));

  umx_sub_destroy(&sub);
  umx_pub_destroy(&pub);
}

TEST_F(UnitTest, concurrent_lookup_exists_and_lifecycle) {
  constexpr int kIterations = 200;
  std::atomic<bool> stop{false};

  std::thread pub_thread([&]() {
    umx_test_s msg{};
    for (int i = 0; i < kIterations; ++i) {
      umx_pub_t pub = UMX_PUB_INITIALIZER;
      ASSERT_EQ(umx_pub_create(&pub, UMX_ID(umx_test)), UMX_OK);
      msg.val = i;
      EXPECT_EQ(umx_pub_publish(pub, &msg), UMX_OK);
      umx_pub_destroy(&pub);
    }
    stop.store(true, std::memory_order_release);
  });

  std::thread sub_thread([&]() {
    umx_test_s msg{};
    while (!stop.load(std::memory_order_acquire)) {
      umx_sub_t sub = UMX_SUB_INITIALIZER;
      ASSERT_EQ(umx_sub_create(&sub, UMX_ID(umx_test)), UMX_OK);
      if (umx_sub_check_update(sub)) {
        EXPECT_EQ(umx_sub_copy(sub, &msg), UMX_OK);
      }
      umx_sub_destroy(&sub);
    }
  });

  std::thread status_thread([&]() {
    while (!stop.load(std::memory_order_acquire)) {
      (void)umx_exists(UMX_ID(umx_test), 0);
      (void)umx_group_count(UMX_ID(umx_test));
      umx_status status{};
      (void)umx_get_topic_status(UMX_ID(umx_test), 0, &status);
    }
  });

  pub_thread.join();
  sub_thread.join();
  status_thread.join();
}

TEST_F(UnitTest, cpp_convenience_publish_copy_and_event_source) {
  umx_test_s sent{};
  sent.val = 7331;
  ASSERT_EQ(umx::publish<umx::msg::umx_test>(sent), UMX_OK);

  umx_test_s received{};
  ASSERT_EQ(umx::copy<umx::msg::umx_test>(received), UMX_OK);
  EXPECT_EQ(received.val, 7331);

  umx::Subscription<umx::msg::umx_test> sub;
  // Drain initial sample
  while (sub.Updated()) {
    sub.Copy(&received);
  }

  umx_ev_t base = UMX_EV_INITIALIZER;
  ASSERT_EQ(umx_ev_create(&base), UMX_EV_OK);
  umx_ev_source_t src = sub.event_source();
  ASSERT_NE(src._handle, nullptr);
  ASSERT_EQ(umx_ev_add(&base, &src, 0), UMX_EV_OK);

  sent.val = 8442;
  ASSERT_EQ(umx::publish<umx::msg::umx_test>(sent), UMX_OK);

  umx_ev_source_t ready[1] = {UMX_EV_SOURCE_INITIALIZER};
  ASSERT_EQ(umx_ev_loop(&base, ready, 1, 100), 1);
  EXPECT_EQ(ready[0]._handle, src._handle);
  ASSERT_TRUE(sub.Update(&received));
  EXPECT_EQ(received.val, 8442);

  ASSERT_EQ(umx_ev_remove(&base, &src), UMX_EV_OK);
  umx_ev_destroy(&base);
}

TEST_F(UnitTest, generated_msg_respects_umx_durability_constant) {
  EXPECT_EQ(UMX_ID(umx_test)->durability, UMX_DURABILITY_DURABLE);
  EXPECT_EQ(UMX_ID(umx_test_volatile)->durability, UMX_DURABILITY_VOLATILE);
  EXPECT_EQ(UMX_ID(umx_test_volatile)->queue_size, 4U);

  umx_test_volatile_s sent{};
  sent.val = 11;
  ASSERT_EQ(umx::publish<umx::msg::umx_test_volatile>(sent), UMX_OK);

  umx_test_volatile_s recv{};
  EXPECT_EQ(umx::copy<umx::msg::umx_test_volatile>(recv), UMX_ERR_NO_ENTRY);

  umx::Subscription<umx::msg::umx_test_volatile> sub;
  EXPECT_FALSE(sub.Updated());

  sent.val = 22;
  ASSERT_EQ(umx::publish<umx::msg::umx_test_volatile>(sent), UMX_OK);
  EXPECT_TRUE(sub.Updated());
  EXPECT_TRUE(sub.Update(&recv));
  EXPECT_EQ(recv.val, 22);
}

TEST_F(UnitTest, lock_free_copy_never_observes_torn_large_payload) {
  struct OddSizePayload {
    uint64_t seq;
    uint64_t check_xor;
    uint8_t bytes[131];  // intentionally non-multiple of sizeof(size_t)
  };
  static const struct umx_metadata torn_test_topic = {
      "umx_torn_read_test", sizeof(OddSizePayload), 0, "", 1, UMX_DURABILITY_DURABLE, 0, 0, {}};

  umx_pub_t pub = UMX_PUB_INITIALIZER;
  ASSERT_EQ(umx_pub_create(&pub, &torn_test_topic), UMX_OK);

  OddSizePayload init{};
  init.seq = 1;
  init.check_xor = 1 ^ 0xA5A5A5A55A5A5A5AULL;
  std::memset(init.bytes, 1, sizeof(init.bytes));
  ASSERT_EQ(umx_pub_publish(pub, &init), UMX_OK);

  constexpr int kWriters = 2;
  constexpr int kReaders = 4;
  constexpr int kWritesPerThread = 2000;
  std::atomic<bool> writers_done{false};
  std::atomic<int> torn_count{0};
  std::atomic<int> total_reads{0};

  std::vector<std::thread> readers;
  readers.reserve(kReaders);
  for (int r = 0; r < kReaders; ++r) {
    readers.emplace_back([&]() {
      umx_sub_t sub = UMX_SUB_INITIALIZER;
      ASSERT_EQ(umx_sub_create(&sub, &torn_test_topic), UMX_OK);
      OddSizePayload msg{};
      int reads = 0;
      while (!writers_done.load(std::memory_order_acquire) || reads < 10) {
        if (umx_sub_copy(sub, &msg) == UMX_OK) {
          ++reads;
          if ((msg.seq ^ 0xA5A5A5A55A5A5A5AULL) != msg.check_xor) {
            torn_count.fetch_add(1, std::memory_order_relaxed);
          }
          const uint8_t expected_byte = static_cast<uint8_t>(msg.seq & 0xFFu);
          for (size_t i = 0; i < sizeof(msg.bytes); ++i) {
            if (msg.bytes[i] != expected_byte) {
              torn_count.fetch_add(1, std::memory_order_relaxed);
              break;
            }
          }
        }
      }
      total_reads.fetch_add(reads, std::memory_order_relaxed);
      umx_sub_destroy(&sub);
    });
  }

  std::vector<std::thread> writers;
  writers.reserve(kWriters);
  for (int w = 0; w < kWriters; ++w) {
    writers.emplace_back([&, w]() {
      OddSizePayload msg{};
      for (int i = 1; i <= kWritesPerThread; ++i) {
        const uint64_t seq = static_cast<uint64_t>(w) * 1000000ULL + static_cast<uint64_t>(i);
        msg.seq = seq;
        msg.check_xor = seq ^ 0xA5A5A5A55A5A5A5AULL;
        std::memset(msg.bytes, static_cast<int>(seq & 0xFFu), sizeof(msg.bytes));
        EXPECT_EQ(umx_pub_publish(pub, &msg), UMX_OK);
      }
    });
  }

  for (auto &t : writers) t.join();
  writers_done.store(true, std::memory_order_release);
  for (auto &t : readers) t.join();

  EXPECT_EQ(torn_count.load(), 0);
  EXPECT_GT(total_reads.load(), 0);
  umx_pub_destroy(&pub);
}

TEST_F(UnitTest, lock_free_copy_queued_zero_extra_slots_and_preemption_skip) {
  static const struct umx_metadata queued_topic = {
      "umx_lock_free_q4_test", sizeof(umx_test_s), 0, "", 4, UMX_DURABILITY_DURABLE, 0, 0, {}};

  umx_pub_t pub = UMX_PUB_INITIALIZER;
  umx_sub_t sub = UMX_SUB_INITIALIZER;
  ASSERT_EQ(umx_pub_create(&pub, &queued_topic), UMX_OK);
  ASSERT_EQ(umx_sub_create(&sub, &queued_topic), UMX_OK);

  auto *node = umx::DeviceMaster::get_instance().GetDeviceNode(queued_topic, 0);
  ASSERT_NE(node, nullptr);
  // Option B: queue_size >= 2 uses zero extra physical slots.
  EXPECT_EQ(physical_slots(*node), 4u);

  // Fill all 4 logical slots; verify full depth when writer is idle.
  for (int i = 10; i < 14; ++i) {
    umx_test_s msg{};
    msg.val = i;
    ASSERT_EQ(umx_pub_publish(pub, &msg), UMX_OK);
  }
  for (int i = 10; i < 14; ++i) {
    umx_test_s got{};
    ASSERT_EQ(umx_sub_copy(sub, &got), UMX_OK);
    EXPECT_EQ(got.val, i);
  }

  // Publish 4 more items (20..23), then simulate a low-priority writer preempted
  // mid-Publish of the 5th item (overwriting oldest slot holding 20).
  for (int i = 20; i < 24; ++i) {
    umx_test_s msg{};
    msg.val = i;
    ASSERT_EQ(umx_pub_publish(pub, &msg), UMX_OK);
  }
  simulate_in_progress_write(*node);

  // A high-priority reader preempting the writer must NOT livelock: it skips
  // the in-progress oldest slot (20) and cleanly reads 21, 22, 23.
  umx_test_s got{};
  ASSERT_EQ(umx_sub_copy(sub, &got), UMX_OK);
  EXPECT_EQ(got.val, 21);
  ASSERT_EQ(umx_sub_copy(sub, &got), UMX_OK);
  EXPECT_EQ(got.val, 22);
  ASSERT_EQ(umx_sub_copy(sub, &got), UMX_OK);
  EXPECT_EQ(got.val, 23);

  // Restore slot by completing a real publish and verify normal operation resumes.
  umx_test_s final_msg{};
  final_msg.val = 99;
  ASSERT_EQ(umx_pub_publish(pub, &final_msg), UMX_OK);
  ASSERT_EQ(umx_sub_copy(sub, &got), UMX_OK);
  EXPECT_EQ(got.val, 99);

  umx_sub_destroy(&sub);
  umx_pub_destroy(&pub);
}

TEST_F(UnitTest, topic_enumeration_and_last_publish_time_us) {
  static const struct umx_metadata enum_topic_a = {
      "umx_enum_test_a", sizeof(umx_test_s), 0, "", 2, UMX_DURABILITY_DURABLE, 0, 0, {}};
  static const struct umx_metadata enum_topic_b = {
      "umx_enum_test_b", sizeof(umx_test_s), 0, "", 1, UMX_DURABILITY_VOLATILE, 0, 0, {}};

  // Null visitor returns 0 cleanly.
  EXPECT_EQ(umx_for_each_topic(nullptr, nullptr), 0u);

  umx_sub_t sub_a = UMX_SUB_INITIALIZER;
  ASSERT_EQ(umx_sub_create(&sub_a, &enum_topic_a), UMX_OK);

  // Before first publish, last_publish_time_us must be 0.
  umx_status st_before{};
  ASSERT_EQ(umx_get_topic_status(&enum_topic_a, 0, &st_before), UMX_OK);
  EXPECT_EQ(st_before.last_publish_time_us, 0u);

  const umx_abstime_us t_before = umx_absolute_time_us();
  umx_pub_t pub_a = UMX_PUB_INITIALIZER;
  ASSERT_EQ(umx_pub_create(&pub_a, &enum_topic_a), UMX_OK);
  umx_test_s msg{};
  msg.val = 7;
  ASSERT_EQ(umx_pub_publish(pub_a, &msg), UMX_OK);
  const umx_abstime_us t_after = umx_absolute_time_us();

  umx_status st_after{};
  ASSERT_EQ(umx_get_topic_status(&enum_topic_a, 0, &st_after), UMX_OK);
  EXPECT_GE(st_after.last_publish_time_us, t_before);
  EXPECT_LE(st_after.last_publish_time_us, t_after);

  // Create second topic and verify umx_for_each_topic visits both with accurate snapshots,
  // and safely allows calling other UMX APIs inside the visitor (no DeviceMaster::lock_ held).
  umx_pub_t pub_b = UMX_PUB_INITIALIZER;
  ASSERT_EQ(umx_pub_create(&pub_b, &enum_topic_b), UMX_OK);

  struct VisitCtx {
    const umx_metadata *meta_a;
    const umx_metadata *meta_b;
    bool found_a{false};
    bool found_b{false};
    uint64_t a_last_pub{0};
    size_t stop_after{0};
    size_t count{0};
  } ctx{&enum_topic_a, &enum_topic_b, false, false, 0, 0, 0};

  const size_t total = umx_for_each_topic(
      [](const umx_metadata *meta, unsigned int instance, const umx_status *status,
         void *user_ctx) -> bool {
        auto *c = static_cast<VisitCtx *>(user_ctx);
        ++c->count;
        // Reentrant UMX introspection call inside visitor must not deadlock.
        umx_status check{};
        EXPECT_EQ(umx_get_topic_status(meta, instance, &check), UMX_OK);
        if (meta == c->meta_a && instance == 0) {
          c->found_a = true;
          c->a_last_pub = status->last_publish_time_us;
          EXPECT_EQ(status->queue_size, 2u);
          EXPECT_EQ(status->subscriber_count, 1u);
          EXPECT_EQ(status->publisher_count, 1u);
        } else if (meta == c->meta_b && instance == 0) {
          c->found_b = true;
          EXPECT_EQ(status->last_publish_time_us, 0u);
        }
        return (c->stop_after == 0) || (c->count < c->stop_after);
      },
      &ctx);

  EXPECT_EQ(total, ctx.count);
  EXPECT_GE(total, 2u);
  EXPECT_TRUE(ctx.found_a);
  EXPECT_TRUE(ctx.found_b);
  EXPECT_EQ(ctx.a_last_pub, st_after.last_publish_time_us);

  // Early termination when visitor returns false.
  ctx.count = 0;
  ctx.stop_after = 1;
  const size_t early = umx_for_each_topic(
      [](const umx_metadata *, unsigned int, const umx_status *, void *user_ctx) -> bool {
        auto *c = static_cast<VisitCtx *>(user_ctx);
        ++c->count;
        return c->count < c->stop_after;
      },
      &ctx);
  EXPECT_EQ(early, 1u);

  // Compile-time FNV-1a name_hash populated by UMX_DEFINE.
  static_assert(umx::topic_hash("umx_test") != 0u, "FNV-1a hash should be non-zero");
  EXPECT_EQ(UMX_ID(umx_test)->name_hash, umx::topic_hash("umx_test"));
  EXPECT_EQ(UMX_ID(umx_test_medium)->name_hash, umx::topic_hash("umx_test_medium"));
  EXPECT_NE(UMX_ID(umx_test)->name_hash, UMX_ID(umx_test_medium)->name_hash);

  umx_sub_destroy(&sub_a);
  umx_pub_destroy(&pub_a);
  umx_pub_destroy(&pub_b);
}

TEST_F(UnitTest, custom_allocator_and_zero_heap_preallocate) {
  static const struct umx_metadata prealloc_topic = {
      "umx_prealloc_test", sizeof(umx_test_s), 0, "", 2, UMX_DURABILITY_DURABLE,
      umx::topic_hash("umx_prealloc_test"), 0, {}};

  // Half-NULL allocator hooks must be rejected.
  auto dummy_alloc = [](size_t n) -> void * { return std::malloc(n); };
  auto dummy_free = [](void *p) { std::free(p); };
  EXPECT_EQ(umx_set_allocator(dummy_alloc, nullptr), UMX_ERR_INVALID);
  EXPECT_EQ(umx_set_allocator(nullptr, dummy_free), UMX_ERR_INVALID);

  // Invalid preallocate arguments rejected.
  EXPECT_EQ(umx_topic_preallocate(nullptr, 0), UMX_ERR_INVALID);
  EXPECT_EQ(umx_topic_preallocate(&prealloc_topic, UMX_MULTI_MAX_INSTANCES), UMX_ERR_INVALID);

  // Install counting allocator.
  static std::atomic<int> alloc_calls{0};
  static std::atomic<int> free_calls{0};
  alloc_calls.store(0);
  free_calls.store(0);

  ASSERT_EQ(umx_set_allocator(
                [](size_t n) -> void * {
                  alloc_calls.fetch_add(1, std::memory_order_relaxed);
                  return std::malloc(n);
                },
                [](void *p) {
                  free_calls.fetch_add(1, std::memory_order_relaxed);
                  std::free(p);
                }),
            UMX_OK);

  // Pre-allocate DeviceNode + ring buffer: must invoke custom allocator twice.
  ASSERT_EQ(umx_topic_preallocate(&prealloc_topic, 0), UMX_OK);
  EXPECT_EQ(alloc_calls.load(), 2);

  // Second preallocate is idempotent (0 new allocations).
  ASSERT_EQ(umx_topic_preallocate(&prealloc_topic, 0), UMX_OK);
  EXPECT_EQ(alloc_calls.load(), 2);

  umx_pub_t pub = UMX_PUB_INITIALIZER;
  ASSERT_EQ(umx_pub_create(&pub, &prealloc_topic), UMX_OK);
  umx_sub_t sub = UMX_SUB_INITIALIZER;
  ASSERT_EQ(umx_sub_create(&sub, &prealloc_topic), UMX_OK);
  EXPECT_EQ(alloc_calls.load(), 3);  // +1 for ReceiverLocal

  // Hot path: Publish() and Copy() must perform ZERO allocations.
  const int allocs_before_hot_path = alloc_calls.load();
  for (int i = 1; i <= 10; ++i) {
    umx_test_s m{};
    m.val = i;
    ASSERT_EQ(umx_pub_publish(pub, &m), UMX_OK);
    umx_test_s out{};
    ASSERT_EQ(umx_sub_copy(sub, &out), UMX_OK);
    EXPECT_EQ(out.val, i);
  }
  EXPECT_EQ(alloc_calls.load(), allocs_before_hot_path);

  // Destroy subscriber before restoring default allocator so free_calls matches.
  umx_sub_destroy(&sub);
  EXPECT_EQ(free_calls.load(), 1);
  umx_pub_destroy(&pub);

  // Restore default allocator.
  ASSERT_EQ(umx_set_allocator(nullptr, nullptr), UMX_OK);
}

TEST_F(UnitTest, loan_publish_discard_busy_and_raii_wrapper) {
  static const struct umx_metadata loan_topic = {
      "umx_loan_test", sizeof(umx_test_large_s), 0, "", 2, UMX_DURABILITY_DURABLE,
      umx::topic_hash("umx_loan_test"), 0, {}};

  umx_pub_t pub = UMX_PUB_INITIALIZER;
  umx_sub_t sub = UMX_SUB_INITIALIZER;
  ASSERT_EQ(umx_pub_create(&pub, &loan_topic), UMX_OK);
  ASSERT_EQ(umx_sub_create(&sub, &loan_topic), UMX_OK);

  // 1) Invalid arguments.
  void *raw = nullptr;
  EXPECT_EQ(umx_pub_loan(UMX_PUB_INITIALIZER, &raw), UMX_ERR_INVALID);
  EXPECT_EQ(umx_pub_loan(pub, nullptr), UMX_ERR_INVALID);
  EXPECT_EQ(umx_pub_publish_loaned(pub, nullptr), UMX_ERR_INVALID);

  // 2) C API loan -> busy on second loan -> publish_loaned -> copy.
  ASSERT_EQ(umx_pub_loan(pub, &raw), UMX_OK);
  ASSERT_NE(raw, nullptr);

  void *raw2 = nullptr;
  EXPECT_EQ(umx_pub_loan(pub, &raw2), UMX_ERR_BUSY);
  EXPECT_EQ(raw2, nullptr);

  auto *large = static_cast<umx_test_large_s *>(raw);
  EXPECT_EQ(large->val, 0);  // pre-zeroed
  large->val = 777;
  ASSERT_EQ(umx_pub_publish_loaned(pub, raw), UMX_OK);
  // Publishing same pointer again without re-loaning must fail.
  EXPECT_EQ(umx_pub_publish_loaned(pub, raw), UMX_ERR_INVALID);

  umx_test_large_s received{};
  ASSERT_EQ(umx_sub_copy(sub, &received), UMX_OK);
  EXPECT_EQ(received.val, 777);

  // 3) Discard releases without publishing.
  ASSERT_EQ(umx_pub_loan(pub, &raw), UMX_OK);
  static_cast<umx_test_large_s *>(raw)->val = 888;
  umx_pub_discard_loan(pub, raw);
  EXPECT_FALSE(umx_sub_check_update(sub));

  umx_sub_destroy(&sub);
  umx_pub_destroy(&pub);

  // 4) C++ RAII LoanedMessage: move, auto-discard, and Publish().
  umx::Publication<umx::msg::umx_test_large> cpp_pub;
  umx::Subscription<umx::msg::umx_test_large> cpp_sub;
  ASSERT_TRUE(cpp_sub.Subscribe());
  // Drain any pre-existing sample.
  if (cpp_sub.Updated()) {
    umx_test_large_s drain{};
    cpp_sub.Copy(drain);
  }

  {
    auto loan = cpp_pub.Loan();
    ASSERT_TRUE(loan);
    // Second concurrent loan must fail (returns empty LoanedMessage).
    EXPECT_FALSE(cpp_pub.Loan());
    loan->val = 1234;
    // Scope exit without Publish() must auto-discard.
  }
  EXPECT_FALSE(cpp_sub.Updated());

  {
    auto loan = cpp_pub.Loan();
    ASSERT_TRUE(loan);
    auto moved = std::move(loan);
    EXPECT_FALSE(loan);
    ASSERT_TRUE(moved);
    moved->val = 4321;
    ASSERT_EQ(moved.Publish(), UMX_OK);
    EXPECT_FALSE(moved);
  }
  umx_test_large_s out{};
  ASSERT_TRUE(cpp_sub.Update(out));
  EXPECT_EQ(out.val, 4321);
}

TEST_F(UnitTest, publication_value_type_and_advertise) {
  static_assert(std::is_same<umx::Publication<umx::msg::umx_test>::ValueType, umx_test_s>::value,
                "Publication::ValueType must be publicly accessible");
  static_assert(std::is_same<umx::PublicationData<umx::msg::umx_test>::ValueType, umx_test_s>::value,
                "PublicationData::ValueType must be publicly accessible");
  static_assert(std::is_same<umx::PublicationMulti<umx::msg::umx_test>::ValueType, umx_test_s>::value,
                "PublicationMulti::ValueType must be publicly accessible");
  static_assert(std::is_same<umx::PublicationMultiData<umx::msg::umx_test>::ValueType, umx_test_s>::value,
                "PublicationMultiData::ValueType must be publicly accessible");
  static_assert(std::is_same<umx::LoanedMessage<umx::msg::umx_test>::ValueType, umx_test_s>::value,
                "LoanedMessage::ValueType must be publicly accessible");

  umx_status before{};
  umx_get_topic_status(UMX_ID(umx_test), 0, &before);

  {
    umx::Publication<umx::msg::umx_test> pub;
    ASSERT_EQ(pub.Advertise(), UMX_OK);
    ASSERT_EQ(pub.Advertise(), UMX_OK);  // idempotent
    ASSERT_NE(pub.handle()._handle, nullptr);

    umx_status after{};
    ASSERT_EQ(umx_get_topic_status(UMX_ID(umx_test), 0, &after), UMX_OK);
    EXPECT_EQ(after.publisher_count, before.publisher_count + 1);
  }

  {
    umx::PublicationMulti<umx::msg::umx_test> pub_m;
    ASSERT_EQ(pub_m.Advertise(), UMX_OK);
    ASSERT_EQ(pub_m.Advertise(), UMX_OK);  // idempotent
    ASSERT_NE(pub_m.handle()._handle, nullptr);
    EXPECT_LT(pub_m.instance(), static_cast<unsigned>(UMX_MULTI_MAX_INSTANCES));
  }
}

TEST_F(UnitTest, compile_time_type_hash_tracks_layout_changes) {
  constexpr uint32_t h1 = umx::type_hash("uint64_t timestamp;int32_t val;", 16, 12);
  constexpr uint32_t h2 = umx::type_hash("uint64_t timestamp;int32_t val;", 16, 12);
  constexpr uint32_t h_field_diff = umx::type_hash("uint64_t timestamp;float val;", 16, 12);
  constexpr uint32_t h_size_diff = umx::type_hash("uint64_t timestamp;int32_t val;", 24, 12);
  constexpr uint32_t h_nopad_diff = umx::type_hash("uint64_t timestamp;int32_t val;", 16, 16);

  static_assert(h1 == h2, "identical layout must produce identical type_hash");
  static_assert(h1 != h_field_diff, "field type change must change type_hash");
  static_assert(h1 != h_size_diff, "struct size change must change type_hash");
  static_assert(h1 != h_nopad_diff, "size_no_padding change must change type_hash");

  EXPECT_NE(UMX_ID(umx_test)->type_hash, 0u);
  EXPECT_NE(UMX_ID(umx_test)->type_hash, UMX_ID(umx_test_large)->type_hash);
  EXPECT_EQ(UMX_ID(umx_test)->type_hash,
            umx::type_hash(UMX_ID(umx_test)->fields, UMX_ID(umx_test)->size,
                           UMX_ID(umx_test)->size_no_padding));
}

TEST_F(UnitTest, subscriber_dropped_count_tracks_overruns) {
  static const struct umx_metadata drop_topic = {
      "umx_drop_count_test", sizeof(umx_test_s), 0, "", 4, UMX_DURABILITY_DURABLE,
      umx::topic_hash("umx_drop_count_test"), umx::type_hash("", sizeof(umx_test_s), 0), {}};

  // Invalid handle safely returns 0.
  EXPECT_EQ(umx_sub_dropped_count(UMX_SUB_INITIALIZER), 0u);

  umx_pub_t pub = UMX_PUB_INITIALIZER;
  umx_sub_t sub = UMX_SUB_INITIALIZER;
  ASSERT_EQ(umx_pub_create(&pub, &drop_topic), UMX_OK);
  ASSERT_EQ(umx_sub_create(&sub, &drop_topic), UMX_OK);
  EXPECT_EQ(umx_sub_dropped_count(sub), 0u);

  // 1) Normal sequential consumption within queue_size (4): 0 drops.
  umx_test_s sample{};
  for (int i = 1; i <= 4; ++i) {
    sample.val = i;
    ASSERT_EQ(umx_pub_publish(pub, &sample), UMX_OK);
  }
  for (int i = 1; i <= 4; ++i) {
    umx_test_s out{};
    ASSERT_EQ(umx_sub_copy(sub, &out), UMX_OK);
    EXPECT_EQ(out.val, i);
  }
  EXPECT_EQ(umx_sub_dropped_count(sub), 0u);

  // 2) Re-reading when no new data arrived must NOT increment dropped_count.
  {
    umx_test_s out{};
    ASSERT_EQ(umx_sub_copy(sub, &out), UMX_OK);
    EXPECT_EQ(out.val, 4);
    EXPECT_EQ(umx_sub_dropped_count(sub), 0u);
  }

  // 3) Overrun: publish 10 samples into queue_size=4 -> 6 dropped, 4 retained (7..10).
  for (int i = 5; i <= 14; ++i) {
    sample.val = i;
    ASSERT_EQ(umx_pub_publish(pub, &sample), UMX_OK);
  }
  umx_test_s out{};
  ASSERT_EQ(umx_sub_copy(sub, &out), UMX_OK);
  EXPECT_EQ(out.val, 11);  // oldest retained is 11 (5..10 dropped = 6)
  EXPECT_EQ(umx_sub_dropped_count(sub), 6u);

  // Drain remaining 3 retained samples (12, 13, 14): dropped_count stays 6.
  for (int expected = 12; expected <= 14; ++expected) {
    ASSERT_EQ(umx_sub_copy(sub, &out), UMX_OK);
    EXPECT_EQ(out.val, expected);
  }
  EXPECT_EQ(umx_sub_dropped_count(sub), 6u);

  // 4) Second overrun: publish 6 more into queue_size=4 -> +2 dropped (cumulative 8).
  for (int i = 15; i <= 20; ++i) {
    sample.val = i;
    ASSERT_EQ(umx_pub_publish(pub, &sample), UMX_OK);
  }
  ASSERT_EQ(umx_sub_copy(sub, &out), UMX_OK);
  EXPECT_EQ(out.val, 17);
  EXPECT_EQ(umx_sub_dropped_count(sub), 8u);

  umx_sub_destroy(&sub);
  umx_pub_destroy(&pub);

  // 5) C++ Subscription::dropped_count() wrapper check.
  umx::Subscription<umx::msg::umx_test_queue_poll> cpp_sub;
  EXPECT_EQ(cpp_sub.dropped_count(), 0u);
  ASSERT_TRUE(cpp_sub.Subscribe());
  EXPECT_EQ(cpp_sub.dropped_count(), 0u);
}

}  // namespace UmxTest
