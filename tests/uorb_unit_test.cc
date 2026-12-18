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

#include "uorb_unit_test.h"

#include <gtest/gtest.h>
#include <uevent/uevent.h>
#include <uorb/publication_multi.h>
#include <uorb/subscription_interval.h>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <thread>
#include <vector>

namespace uORBTest {

class TestableSubscriptionInterval final : public uorb::SubscriptionInterval<uorb::msg::orb_test> {
 public:
  using uorb::SubscriptionInterval<uorb::msg::orb_test>::CalculateNextUpdateTime;
};

TEST_F(UnitTest, subscription_interval_handles_initial_time_less_than_interval) {
  constexpr uint32_t interval_us = 60 * 1000 * 1000;
  constexpr orb_abstime_us now = 1000;

  EXPECT_EQ(TestableSubscriptionInterval::CalculateNextUpdateTime(0, interval_us, now), now);
}

TEST_F(UnitTest, unadvertise) {
  // try to advertise and see whether we get the right instance
  orb_pub_t pfd[4] = {ORB_PUB_INITIALIZER, ORB_PUB_INITIALIZER,
                               ORB_PUB_INITIALIZER, ORB_PUB_INITIALIZER};
  unsigned instance_test[4]{};
  orb_test_s t{};

  for (int i = 0; i < 4; ++i) {
    EXPECT_EQ(orb_pub_create_multi(&pfd[i], ORB_ID(orb_multitest), &instance_test[i]), ORB_OK);
    EXPECT_EQ(instance_test[i], i) << "got wrong instance";
    orb_pub_publish(pfd[i], &t);
  }

  for (auto &i : pfd) {
    orb_pub_destroy(&i);
  }
}

TEST_F(UnitTest, publication_multi_reports_eexist_when_instances_are_full) {
  orb_pub_t publications[ORB_MULTI_MAX_INSTANCES] = {};
  unsigned instances[ORB_MULTI_MAX_INSTANCES]{};

  for (unsigned index = 0; index < ORB_MULTI_MAX_INSTANCES; ++index) {
    EXPECT_EQ(orb_pub_create_multi(&publications[index], ORB_ID(orb_test_medium), &instances[index]), ORB_OK);
    EXPECT_NE(publications[index]._handle, nullptr);
    EXPECT_EQ(instances[index], index);
  }

  unsigned extra_instance = 0;
  orb_pub_t extra_pub = ORB_PUB_INITIALIZER;
  EXPECT_EQ(orb_pub_create_multi(&extra_pub, ORB_ID(orb_test_medium), &extra_instance), ORB_ERR_EXIST);

  for (auto &publication : publications) {
    orb_pub_destroy(&publication);
  }
}

TEST_F(UnitTest, subscription_multi_reports_einval_for_invalid_instance) {
  orb_sub_t subscription = ORB_SUB_INITIALIZER;
  EXPECT_EQ(orb_sub_create_multi(&subscription, ORB_ID(orb_test), ORB_MULTI_MAX_INSTANCES), ORB_ERR_INVALID);
}

TEST_F(UnitTest, rejects_null_arguments) {
  orb_test_s msg{};

  EXPECT_EQ(orb_pub_create(nullptr, ORB_ID(orb_test)), ORB_ERR_INVALID);
  EXPECT_EQ(orb_pub_create_multi(nullptr, ORB_ID(orb_test), nullptr), ORB_ERR_INVALID);
  EXPECT_EQ(orb_sub_create(nullptr, ORB_ID(orb_test)), ORB_ERR_INVALID);
  EXPECT_EQ(orb_sub_create_multi(nullptr, ORB_ID(orb_test), 0), ORB_ERR_INVALID);

  orb_pub_destroy(nullptr);
  orb_sub_destroy(nullptr);

  orb_pub_t empty_pub = ORB_PUB_INITIALIZER;
  EXPECT_EQ(orb_pub_publish(empty_pub, &msg), ORB_ERR_INVALID);

  orb_pub_t publication = ORB_PUB_INITIALIZER;
  EXPECT_EQ(orb_pub_create(&publication, ORB_ID(orb_test)), ORB_OK);
  ASSERT_NE(publication._handle, nullptr);

  EXPECT_EQ(orb_pub_publish(publication, nullptr), ORB_ERR_INVALID);

  EXPECT_EQ(orb_pub_publish_once(nullptr, &msg), ORB_ERR_INVALID);
  EXPECT_EQ(orb_pub_publish_once(ORB_ID(orb_test), nullptr), ORB_ERR_INVALID);

  orb_sub_t empty_sub = ORB_SUB_INITIALIZER;
  EXPECT_EQ(orb_sub_copy(empty_sub, &msg), ORB_ERR_INVALID);

  orb_sub_t subscription = ORB_SUB_INITIALIZER;
  EXPECT_EQ(orb_sub_create(&subscription, ORB_ID(orb_test)), ORB_OK);
  ASSERT_NE(subscription._handle, nullptr);

  EXPECT_EQ(orb_sub_copy(subscription, nullptr), ORB_ERR_INVALID);

  EXPECT_EQ(orb_sub_copy_once(nullptr, &msg), ORB_ERR_INVALID);
  EXPECT_EQ(orb_sub_copy_once(ORB_ID(orb_test), nullptr), ORB_ERR_INVALID);

  EXPECT_FALSE(orb_sub_check_update(empty_sub));

  EXPECT_FALSE(orb_exists(nullptr, 0));
  EXPECT_EQ(orb_group_count(nullptr), 0U);

  EXPECT_EQ(orb_get_topic_status(nullptr, 0, nullptr), ORB_ERR_INVALID);

  orb_sub_destroy(&subscription);
  orb_pub_destroy(&publication);
}

TEST_F(UnitTest, destroy_resets_handles_and_is_idempotent) {
  orb_pub_t publication = ORB_PUB_INITIALIZER;
  EXPECT_EQ(orb_pub_create(&publication, ORB_ID(orb_test)), ORB_OK);
  ASSERT_NE(publication._handle, nullptr);

  orb_pub_destroy(&publication);
  EXPECT_EQ(publication._handle, nullptr);

  // Repeated destroy is a safe no-op.
  orb_pub_destroy(&publication);
  EXPECT_EQ(publication._handle, nullptr);

  orb_sub_t subscription = ORB_SUB_INITIALIZER;
  EXPECT_EQ(orb_sub_create(&subscription, ORB_ID(orb_test)), ORB_OK);
  ASSERT_NE(subscription._handle, nullptr);

  orb_sub_destroy(&subscription);
  EXPECT_EQ(subscription._handle, nullptr);

  // Repeated destroy is a safe no-op.
  orb_sub_destroy(&subscription);
  EXPECT_EQ(subscription._handle, nullptr);
}

TEST_F(UnitTest, uevent_poll_rejects_invalid_arguments) {
  orb_sub_t subscription = ORB_SUB_INITIALIZER;
  EXPECT_EQ(orb_sub_create(&subscription, ORB_ID(orb_test)), ORB_OK);
  ASSERT_NE(subscription._handle, nullptr);
  uevent_source_t src = orb_sub_event_source(subscription);
  uevent_source_t ready[1] = {UEVENT_SOURCE_INITIALIZER};

  EXPECT_EQ(uevent_add(nullptr, &src, 0), UEVENT_ERR_INVALID);

  uevent_t fake_base = {reinterpret_cast<void *>(0x1)};
  EXPECT_EQ(uevent_add(&fake_base, nullptr, 0), UEVENT_ERR_INVALID);

  EXPECT_EQ(uevent_remove(nullptr, &src), UEVENT_ERR_INVALID);

  EXPECT_EQ(uevent_remove(&fake_base, nullptr), UEVENT_ERR_INVALID);

  EXPECT_EQ(uevent_loop(nullptr, ready, 1, 0), UEVENT_ERR_INVALID);

  uevent_t base = UEVENT_INITIALIZER;
  uevent_create(&base);
  ASSERT_NE(base._handle, nullptr);

  EXPECT_EQ(uevent_loop(&base, nullptr, 1, 0), UEVENT_ERR_INVALID);

  EXPECT_EQ(uevent_loop(&base, ready, 0, 0), UEVENT_ERR_INVALID);

  EXPECT_EQ(uevent_loopbreak(nullptr), UEVENT_ERR_INVALID);

  uevent_destroy(&base);
  orb_sub_destroy(&subscription);
}

TEST_F(UnitTest, single_topic) {
  orb_test_s t{};
  orb_test_s u{};
  orb_pub_t ptopic = ORB_PUB_INITIALIZER;

  t.val = 0;
  EXPECT_EQ(orb_pub_create_multi(&ptopic, ORB_ID(orb_test), nullptr), ORB_OK);

  ASSERT_NE(ptopic._handle, nullptr) << "advertise failed:" << errno;

  orb_pub_publish(ptopic, &t);

  orb_sub_t sfd = ORB_SUB_INITIALIZER;
  EXPECT_EQ(orb_sub_create_multi(&sfd, ORB_ID(orb_test), 0), ORB_OK);

  ASSERT_NE(sfd._handle, nullptr) << "subscribe failed: " << errno;

  u.val = 1;

  ASSERT_EQ(orb_sub_copy(sfd, &u), ORB_OK) << "copy(1) failed: " << errno;

  ASSERT_EQ(u.val, t.val) << "copy(1) mismatch";

  ASSERT_FALSE(orb_sub_check_update(sfd)) << "spurious updated flag";

  t.val = 2;

  ASSERT_EQ(orb_pub_publish(ptopic, &t), ORB_OK) << "publish failed";

  ASSERT_TRUE(orb_sub_check_update(sfd)) << "missing updated flag";
  ASSERT_EQ(orb_sub_copy(sfd, &u), ORB_OK) << "copy(2) failed: " << errno;

  ASSERT_EQ(u.val, t.val) << "copy(2) mismatch";

  // Publish twice
  ASSERT_EQ(orb_pub_publish(ptopic, &t), ORB_OK) << "publish failed";
  ASSERT_EQ(orb_pub_publish(ptopic, &t), ORB_OK) << "publish failed";

  ASSERT_TRUE(orb_sub_check_update(sfd)) << "missing updated flag";
  ASSERT_EQ(orb_sub_copy(sfd, &u), ORB_OK) << "copy failed";

  ASSERT_FALSE(orb_sub_check_update(sfd)) << "need to fail this time";
  ASSERT_EQ(orb_sub_copy(sfd, &u), ORB_OK) << "copy failed";

  orb_sub_destroy(&sfd);

  orb_pub_destroy(&ptopic);
}

TEST_F(UnitTest, once_pub_sub) {
  orb_test_s pub_data{};

  ASSERT_EQ(orb_pub_publish_once(ORB_ID(orb_test), &pub_data), ORB_OK)
      << "publish(1) failed: " << errno;

  orb_test_s sub_data{};
  sub_data.val = 1;

  ASSERT_EQ(orb_sub_copy_once(ORB_ID(orb_test), &sub_data), ORB_OK)
      << "copy(1) failed: " << errno;

  ASSERT_EQ(sub_data.val, pub_data.val) << "copy(1) mismatch";

  pub_data.val = 2;
  ASSERT_EQ(orb_pub_publish_once(ORB_ID(orb_test), &pub_data), ORB_OK)
      << "publish(2) failed" << errno;

  ASSERT_EQ(orb_sub_copy_once(ORB_ID(orb_test), &sub_data), ORB_OK)
      << "copy(2) failed: " << errno;

  ASSERT_EQ(sub_data.val, pub_data.val) << "copy(2) mismatch";
}

TEST_F(UnitTest, orb_copy_once_reads_latest_queued_sample) {
  orb_test_medium_s pub_data{};
  orb_pub_t publication = ORB_PUB_INITIALIZER;
  EXPECT_EQ(orb_pub_create(&publication, ORB_ID(orb_test_medium_queue)), ORB_OK);
  ASSERT_NE(publication._handle, nullptr) << "advertise failed: " << errno;

  const int queue_size = ORB_ID(orb_test_medium_queue)->o_queue_size;
  const int last_value = queue_size * 2 + 3;

  for (int value = 0; value <= last_value; ++value) {
    pub_data.val = value;
    ASSERT_EQ(orb_pub_publish(publication, &pub_data), ORB_OK) << "publish failed: " << errno;
  }

  orb_test_medium_s sub_data{};
  ASSERT_EQ(orb_sub_copy_once(ORB_ID(orb_test_medium_queue), &sub_data), ORB_OK) << "copy failed: " << errno;
  EXPECT_EQ(sub_data.val, last_value);

  orb_pub_destroy(&publication);
}

TEST_F(UnitTest, multi_topic) {
  orb_pub_t pfd[4] = {ORB_PUB_INITIALIZER, ORB_PUB_INITIALIZER,
                               ORB_PUB_INITIALIZER, ORB_PUB_INITIALIZER};

  /* this routine tests the multi-topic support */
  {
    orb_test_s pub_data{};
    orb_test_s sub_data{};

    unsigned instance0;
    EXPECT_EQ(orb_pub_create_multi(&pfd[0], ORB_ID(orb_multitest), &instance0), ORB_OK);

    unsigned instance1;
    EXPECT_EQ(orb_pub_create_multi(&pfd[1], ORB_ID(orb_multitest), &instance1), ORB_OK);

    ASSERT_EQ(instance0, 0) << "mult. id0: " << instance0;

    ASSERT_EQ(instance1, 1) << "mult. id1: " << instance1;

    pub_data.val = 103;

    ASSERT_EQ(orb_pub_publish(pfd[0], &pub_data), ORB_OK) << "mult. pub0 fail";

    pub_data.val = 203;

    ASSERT_EQ(orb_pub_publish(pfd[1], &pub_data), ORB_OK) << "mult. pub1 fail";

    /* subscribe to both topics and ensure valid data is received */
    orb_sub_t sfd0 = ORB_SUB_INITIALIZER;
    EXPECT_EQ(orb_sub_create_multi(&sfd0, ORB_ID(orb_multitest), 0), ORB_OK);

    ASSERT_EQ(orb_sub_copy(sfd0, &sub_data), ORB_OK) << "sub #0 copy failed: " << errno;

    ASSERT_EQ(sub_data.val, 103) << "sub #0 val. mismatch: " << sub_data.val;

    orb_sub_t sfd1 = ORB_SUB_INITIALIZER;
    EXPECT_EQ(orb_sub_create_multi(&sfd1, ORB_ID(orb_multitest), 1), ORB_OK);

    ASSERT_EQ(orb_sub_copy(sfd1, &sub_data), ORB_OK) << "sub #1 copy failed: " << errno;

    ASSERT_EQ(sub_data.val, 203) << "sub #1 val. mismatch: " << sub_data.val;

    latency_test<orb_test_s>(ORB_ID(orb_test));

    orb_sub_destroy(&sfd0);
    orb_sub_destroy(&sfd1);
  }
  {
    /* For these tests 0 and 1 instances are taken from before, therefore
     * continue with 2 and 3. */

    // try multi-topic support subscribing before publishing

    /* Subscribe first and advertise afterwards. */
    orb_sub_t sfd2 = ORB_SUB_INITIALIZER;
    EXPECT_EQ(orb_sub_create_multi(&sfd2, ORB_ID(orb_multitest), 2), ORB_OK);

    ASSERT_NE(sfd2._handle, nullptr) << "errno: " << errno;

    orb_test_s pub_data{};
    orb_test_s sub_data{};

    pub_data.val = 0;

    unsigned int instance2;
    EXPECT_EQ(orb_pub_create_multi(&pfd[2], ORB_ID(orb_multitest), &instance2), ORB_OK);
    ASSERT_EQ(instance2, 2) << "mult. id2: " << instance2;

    unsigned int instance3;
    EXPECT_EQ(orb_pub_create_multi(&pfd[3], ORB_ID(orb_multitest), &instance3), ORB_OK);
    ASSERT_EQ(instance3, 3) << "mult. id3: " << instance3;

    pub_data.val = 204;
    ASSERT_EQ(orb_pub_publish(pfd[2], &pub_data), ORB_OK) << "mult. pub0 fail";

    pub_data.val = 304;
    ASSERT_EQ(orb_pub_publish(pfd[3], &pub_data), ORB_OK) << "mult. pub1 fail";

    ASSERT_EQ(orb_sub_copy(sfd2, &sub_data), ORB_OK) << "sub #2 copy failed: " << errno;
    orb_sub_destroy(&sfd2);

    ASSERT_EQ(sub_data.val, 204) << "sub #3 val. mismatch: " << sub_data.val;

    orb_sub_t sfd3 = ORB_SUB_INITIALIZER;
    EXPECT_EQ(orb_sub_create_multi(&sfd3, ORB_ID(orb_multitest), 3), ORB_OK);
    ASSERT_EQ(orb_sub_copy(sfd3, &sub_data), ORB_OK) << "sub #3 copy failed: " << errno;
    orb_sub_destroy(&sfd3);

    ASSERT_EQ(sub_data.val, 304) << "sub #3 val. mismatch: " << sub_data.val;
  }

  // we still have the advertisements from the previous test_multi calls.
  for (auto &i : pfd) {
    orb_pub_destroy(&i);
  }
}

TEST_F(UnitTest, multi_topic2_queue_simulation) {
  // test: first subscribe, then advertise

  std::atomic_bool thread_should_exit{false};
  const int num_instances = 3;
  orb_sub_t orb_data_fd[3] = {ORB_SUB_INITIALIZER, ORB_SUB_INITIALIZER,
                                        ORB_SUB_INITIALIZER};
  int orb_data_next = 0;

  for (unsigned i = 0; i < num_instances; ++i) {
    orb_sub_create_multi(&orb_data_fd[i], ORB_ID(orb_test_medium_multi), i);
  }

  std::thread pub_test_multi2_main([&]() {
    int data_next_idx = 0;
    const int num_instances = 3;
    orb_pub_t orb_pub[3] = {ORB_PUB_INITIALIZER, ORB_PUB_INITIALIZER,
                                     ORB_PUB_INITIALIZER};
    orb_test_medium_s data_topic{};

    for (unsigned i = 0; i < num_instances; ++i) {
      unsigned idx = i;
      orb_pub_create_multi(&orb_pub[i], ORB_ID(orb_test_medium_multi), &idx);

      if (idx != i) {
        thread_should_exit = true;
        ORB_ERROR("Got wrong instance! should be: %i, but is %i", i, idx);
        return -1;
      }
    }

    usleep(100 * 1000);

    int message_counter = 0;
    int num_messages = 50 * num_instances;

    while (message_counter++ < num_messages) {
      usleep(2);  // make sure the timestamps are different
      auto &pub = orb_pub[data_next_idx];

      data_topic.timestamp = orb_absolute_time_us();
      data_topic.val = data_next_idx;

      orb_pub_publish(pub, &data_topic);

      data_next_idx = (data_next_idx + 1) % num_instances;

      if (data_next_idx == 0) {
        usleep(50 * 1000);
      }
    }

    usleep(100 * 1000);
    thread_should_exit = true;

    for (auto &i : orb_pub) {
      orb_pub_destroy(&i);
    }
    return 0;
  });

  orb_abstime_us last_time = 0;

  while (!thread_should_exit.load()) {
    usleep(1000);

    auto &orb_data_cur_fd = orb_data_fd[orb_data_next];

    if (orb_sub_check_update(orb_data_cur_fd)) {
      orb_test_medium_s msg{};
      orb_sub_copy(orb_data_cur_fd, &msg);

      if (last_time != 0) {
        ASSERT_LT(last_time, msg.timestamp) << "Timestamp not increasing!";
      }
      last_time = msg.timestamp;

      orb_data_next = (orb_data_next + 1) % num_instances;
    }
  }

  pub_test_multi2_main.join();

  for (auto &i : orb_data_fd) {
    orb_sub_destroy(&i);
  }
}  // namespace uORBTest

TEST_F(UnitTest, queue) {
  orb_test_medium_s pub_data{};
  orb_test_medium_s sub_data{};
  orb_pub_t ptopic = ORB_PUB_INITIALIZER;

  orb_sub_t sfd = ORB_SUB_INITIALIZER;
  EXPECT_EQ(orb_sub_create(&sfd, ORB_ID(orb_test_medium_queue)), ORB_OK);

  ASSERT_NE(sfd._handle, nullptr) << "subscribe failed: " << errno;

  while (orb_sub_check_update(sfd)) {
    ASSERT_EQ(orb_sub_copy(sfd, &sub_data), ORB_OK) << "drain stale sample failed: " << errno;
  }

  const int queue_size = ORB_ID(orb_test_medium_queue)->o_queue_size;
  pub_data.val = 0;
  EXPECT_EQ(orb_pub_create(&ptopic, ORB_ID(orb_test_medium_queue)), ORB_OK);
  ASSERT_NE(ptopic._handle, nullptr) << "advertise failed: " << errno;

  orb_pub_publish(ptopic, &pub_data);

  ASSERT_TRUE(orb_sub_check_update(sfd)) << "update flag not set";

  ASSERT_EQ(orb_sub_copy(sfd, &sub_data), ORB_OK) << "copy(1) failed: " << errno;

  ASSERT_EQ(sub_data.val, pub_data.val) << "copy(1) mismatch";

  ASSERT_FALSE(orb_sub_check_update(sfd)) << "spurious updated flag";

  // no messages in the queue anymore

  //  Testing to write some elements...

  for (int i = 0; i < queue_size - 2; ++i) {
    pub_data.val = i;
    orb_pub_publish(ptopic, &pub_data);
  }

  for (int i = 0; i < queue_size - 2; ++i) {
    ASSERT_TRUE(orb_sub_check_update(sfd)) << "update flag not set, element " << i;
    orb_sub_copy(sfd, &sub_data);
    ASSERT_EQ(sub_data.val, i) << "got wrong element from the queue (got"
                               << sub_data.val << "should be" << i << ")";
  }

  ASSERT_FALSE(orb_sub_check_update(sfd))
      << "update flag set, element " << queue_size;

  //  Testing overflow...
  int overflow_by = 3;

  for (int i = 0; i < queue_size + overflow_by; ++i) {
    pub_data.val = i;
    orb_pub_publish(ptopic, &pub_data);
  }

  for (int i = 0; i < queue_size; ++i) {
    ASSERT_TRUE(orb_sub_check_update(sfd)) << "update flag not set, element " << i;
    orb_sub_copy(sfd, &sub_data);
    ASSERT_EQ(sub_data.val, i + overflow_by)
        << "got wrong element from the queue (got " << sub_data.val
        << "should be" << i + overflow_by << ")";
  }

  ASSERT_FALSE(orb_sub_check_update(sfd))
      << "update flag set, element " << queue_size;

  //  Testing underflow...

  for (int i = 0; i < queue_size; ++i) {
    ASSERT_FALSE(orb_sub_check_update(sfd)) << "update flag set, element " << i;
    orb_sub_copy(sfd, &sub_data);
    ASSERT_EQ(sub_data.val, queue_size + overflow_by - 1)
        << "got wrong element from the queue (got " << sub_data.val
        << ", should be " << queue_size + overflow_by - 1 << ")";
  }

  pub_data.val = 943;
  orb_pub_publish(ptopic, &pub_data);
  ASSERT_TRUE(orb_sub_check_update(sfd)) << "update flag not set, element " << -1;

  orb_sub_copy(sfd, &sub_data);
  ASSERT_EQ(sub_data.val, pub_data.val)
      << "got wrong element from the queue (got " << sub_data.val
      << ", should be " << pub_data.val << ")";

  orb_pub_destroy(&ptopic);
  orb_sub_destroy(&sfd);
}

TEST_F(UnitTest, wrap_around) {
  orb_test_medium_s pub_data{};
  orb_test_medium_s sub_data{};
  orb_pub_t ptopic = ORB_PUB_INITIALIZER;

  orb_sub_t sfd = ORB_SUB_INITIALIZER;
  EXPECT_EQ(orb_sub_create(&sfd, ORB_ID(orb_test_medium_wrap_around)), ORB_OK);

  ASSERT_NE(sfd._handle, nullptr) << "subscribe failed: " << errno;

  const int queue_size = 16;
  pub_data.val = 0;
  EXPECT_EQ(orb_pub_create(&ptopic, ORB_ID(orb_test_medium_wrap_around)), ORB_OK);
  ASSERT_NE(ptopic._handle, nullptr) << "advertise failed: " << errno;
  orb_pub_publish(ptopic, &pub_data);

  // Set generation to the location where wrap-around is about to be
  {
    auto node = uorb::DeviceMaster::get_instance().GetDeviceNode(
        *ORB_ID(orb_test_medium_wrap_around), 0);
    ASSERT_NE(node, nullptr);
    set_generation(*node, unsigned(-(queue_size / 2)));

    // Refresh the subscriber's generation
    for (int i = 0; i < queue_size; i++) {
      if (!orb_sub_check_update(sfd)) {
        break;
      }
      orb_sub_copy(sfd, &sub_data);
    }
  }

  orb_pub_publish(ptopic, &pub_data);

  ASSERT_TRUE(orb_sub_check_update(sfd)) << "update flag not set";

  ASSERT_EQ(orb_sub_copy(sfd, &sub_data), ORB_OK) << "copy(1) failed: " << errno;

  ASSERT_EQ(sub_data.val, pub_data.val) << "copy(1) mismatch";

  ASSERT_FALSE(orb_sub_check_update(sfd)) << "spurious updated flag";

  // no messages in the queue anymore

  //  Testing to write some elements...

  for (int i = 0; i < queue_size - 2; ++i) {
    pub_data.val = i;
    orb_pub_publish(ptopic, &pub_data);
  }

  for (int i = 0; i < queue_size - 2; ++i) {
    ASSERT_TRUE(orb_sub_check_update(sfd)) << "update flag not set, element " << i;
    orb_sub_copy(sfd, &sub_data);
    ASSERT_EQ(sub_data.val, i) << "got wrong element from the queue (got"
                               << sub_data.val << "should be" << i << ")";
  }

  ASSERT_FALSE(orb_sub_check_update(sfd))
      << "update flag set, element " << queue_size;

  //  Testing overflow...
  int overflow_by = 3;

  for (int i = 0; i < queue_size + overflow_by; ++i) {
    pub_data.val = i;
    orb_pub_publish(ptopic, &pub_data);
  }

  for (int i = 0; i < queue_size; ++i) {
    ASSERT_TRUE(orb_sub_check_update(sfd)) << "update flag not set, element " << i;
    orb_sub_copy(sfd, &sub_data);
    ASSERT_EQ(sub_data.val, i + overflow_by)
        << "got wrong element from the queue (got " << sub_data.val
        << "should be" << i + overflow_by << ")";
  }

  ASSERT_FALSE(orb_sub_check_update(sfd))
      << "update flag set, element " << queue_size;

  //  Testing underflow...

  for (int i = 0; i < queue_size; ++i) {
    ASSERT_FALSE(orb_sub_check_update(sfd)) << "update flag set, element " << i;
    orb_sub_copy(sfd, &sub_data);
    ASSERT_EQ(sub_data.val, queue_size + overflow_by - 1)
        << "got wrong element from the queue (got " << sub_data.val
        << ", should be " << queue_size + overflow_by - 1 << ")";
  }

  pub_data.val = 943;
  orb_pub_publish(ptopic, &pub_data);
  ASSERT_TRUE(orb_sub_check_update(sfd)) << "update flag not set, element " << -1;

  orb_sub_copy(sfd, &sub_data);
  ASSERT_EQ(sub_data.val, pub_data.val)
      << "got wrong element from the queue (got " << sub_data.val
      << ", should be " << pub_data.val << ")";

  orb_pub_destroy(&ptopic);
  orb_sub_destroy(&sfd);
}

TEST_F(UnitTest, queue_poll_notify) {
  orb_test_medium_s t{};
  std::atomic<int> num_messages_sent{0};
  std::atomic_bool thread_should_exit{false};

  orb_sub_t sfd = ORB_SUB_INITIALIZER;
  EXPECT_EQ(orb_sub_create(&sfd, ORB_ID(orb_test_queue_poll)), ORB_OK);
  ASSERT_NE(sfd._handle, nullptr)
      << "subscribe failed: " << errno;

  std::thread test_queue_thread{[&]() {
    orb_test_medium_s pub_data{};
    orb_pub_t ptopic = ORB_PUB_INITIALIZER;
    const int queue_size = ORB_ID(orb_test_queue_poll)->o_queue_size;
    EXPECT_EQ(orb_pub_create(&ptopic, ORB_ID(orb_test_queue_poll)), ORB_OK);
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
        orb_pub_publish(ptopic, &pub_data);
        ++pub_data.val;
      }

      message_counter += burst_counter;
      usleep(20 * 1000);  // give subscriber a chance to catch up
    }

    num_messages_sent = pub_data.val;
    usleep(100 * 1000);
    thread_should_exit = true;
    orb_pub_destroy(&ptopic);
  }};

  int next_expected_val = 0;
  uevent_t poll = UEVENT_INITIALIZER;
  uevent_create(&poll);
  ASSERT_NE(poll._handle, nullptr);
  uevent_source_t src = orb_sub_event_source(sfd);
  ASSERT_NE(src._handle, nullptr);
  ASSERT_EQ(uevent_add(&poll, &src, 0), 0);

  while (!thread_should_exit.load()) {
    uevent_source_t ready[1] = {UEVENT_SOURCE_INITIALIZER};
    int poll_ret = uevent_loop(&poll, ready, 1, 500);
    ASSERT_GE(poll_ret, 0) << "poll error (" << poll_ret << "," << errno << ")";

    if (thread_should_exit.load()) {
      break;
    }

    ASSERT_NE(poll_ret, 0) << "poll timeout";

    if (poll_ret > 0 && ready[0]._handle == src._handle) {
      orb_sub_copy(sfd, &t);
      ASSERT_EQ(next_expected_val, t.val) << "copy mismatch";
      ++next_expected_val;
    }
  }

  ASSERT_EQ(uevent_remove(&poll, &src), 0);
  uevent_destroy(&poll);
  test_queue_thread.join();

  orb_sub_destroy(&sfd);

  ASSERT_EQ(num_messages_sent.load(), next_expected_val)
      << "number of sent and received messages mismatch";
}

TEST_F(UnitTest, poll_timeout_semantics) {
  orb_sub_t sub = ORB_SUB_INITIALIZER;
  EXPECT_EQ(orb_sub_create(&sub, ORB_ID(orb_test)), ORB_OK);
  ASSERT_NE(sub._handle, nullptr);

  // Drain any pre-existing updates from other test cases.
  orb_test_s drain{};
  for (int i = 0; i < 8 && orb_sub_check_update(sub); ++i) {
    ASSERT_EQ(orb_sub_copy(sub, &drain), ORB_OK);
  }

  uevent_t poll = UEVENT_INITIALIZER;
  uevent_create(&poll);
  ASSERT_NE(poll._handle, nullptr);
  uevent_source_t src = orb_sub_event_source(sub);
  ASSERT_NE(src._handle, nullptr);
  ASSERT_EQ(uevent_add(&poll, &src, 0), 0);

  uevent_source_t ready[1] = {UEVENT_SOURCE_INITIALIZER};

  const auto zero_start = std::chrono::steady_clock::now();
  EXPECT_EQ(uevent_loop(&poll, ready, 1, 0), 0);
  const auto zero_elapsed_ms =
      std::chrono::duration_cast<std::chrono::milliseconds>(
          std::chrono::steady_clock::now() - zero_start)
          .count();
  EXPECT_LT(zero_elapsed_ms, 200);

  orb_pub_t pub = ORB_PUB_INITIALIZER;
  EXPECT_EQ(orb_pub_create(&pub, ORB_ID(orb_test)), ORB_OK);
  ASSERT_NE(pub._handle, nullptr);

  std::thread publisher([&]() {
    std::this_thread::sleep_for(std::chrono::milliseconds(40));
    orb_test_s msg{};
    msg.val = 999;
    EXPECT_EQ(orb_pub_publish(pub, &msg), ORB_OK);
  });

  const auto neg_start = std::chrono::steady_clock::now();
  EXPECT_EQ(uevent_loop(&poll, ready, 1, -5), 1);
  const auto neg_elapsed_ms =
      std::chrono::duration_cast<std::chrono::milliseconds>(
          std::chrono::steady_clock::now() - neg_start)
          .count();
  EXPECT_GE(neg_elapsed_ms, 25);
  EXPECT_EQ(ready[0]._handle, src._handle);

  publisher.join();
  ASSERT_EQ(uevent_remove(&poll, &src), 0);
  uevent_destroy(&poll);
  orb_pub_destroy(&pub);
  orb_sub_destroy(&sub);
}

TEST_F(UnitTest, concurrent_publish_copy_with_multiple_handles) {
  constexpr int kPublisherCount = 2;
  constexpr int kSubscriberCount = 3;
  constexpr int kMessagesPerPublisher = 200;

  orb_pub_t publications[kPublisherCount] = {};
  for (auto &publication : publications) {
    EXPECT_EQ(orb_pub_create(&publication, ORB_ID(orb_test_medium)), ORB_OK);
    ASSERT_NE(publication._handle, nullptr);
  }

  orb_sub_t subscriptions[kSubscriberCount] = {};
  for (auto &subscription : subscriptions) {
    EXPECT_EQ(orb_sub_create(&subscription, ORB_ID(orb_test_medium)), ORB_OK);
    ASSERT_NE(subscription._handle, nullptr);
  }

  std::atomic<int> total_published{0};
  std::atomic<int> total_busy{0};
  std::atomic<int> total_copied{0};
  std::atomic_bool publishers_done{false};
  std::vector<std::thread> publishers;
  std::vector<std::thread> subscribers;

  for (int publisher_index = 0; publisher_index < kPublisherCount;
       ++publisher_index) {
    publishers.emplace_back([&, publisher_index]() {
      orb_test_medium_s msg{};
      for (int message_index = 0; message_index < kMessagesPerPublisher;
           ++message_index) {
        msg.timestamp = orb_absolute_time_us();
        msg.val = publisher_index * kMessagesPerPublisher + message_index;
        const orb_err err = orb_pub_publish(publications[publisher_index], &msg);
        ASSERT_TRUE(err == ORB_OK || err == ORB_ERR_BUSY);
        if (err == ORB_OK) {
          total_published.fetch_add(1, std::memory_order_relaxed);
        } else {
          total_busy.fetch_add(1, std::memory_order_relaxed);
        }
        std::this_thread::yield();
      }
    });
  }

  for (auto &subscription : subscriptions) {
    subscribers.emplace_back([&, subscription_ptr = &subscription]() {
      orb_test_medium_s msg{};
      while (!publishers_done.load(std::memory_order_acquire) ||
             orb_sub_check_update(*subscription_ptr)) {
        if (orb_sub_check_update(*subscription_ptr)) {
          ASSERT_EQ(orb_sub_copy(*subscription_ptr, &msg), ORB_OK);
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

  ASSERT_EQ(total_published.load() + total_busy.load(), kPublisherCount * kMessagesPerPublisher);
  ASSERT_GT(total_published.load(), 0);
  ASSERT_GT(total_copied.load(), 0);

  for (auto &subscription : subscriptions) {
    orb_sub_destroy(&subscription);
  }
  for (auto &publication : publications) {
    orb_pub_destroy(&publication);
  }
}

TEST_F(UnitTest, subscription_interval_boundary_conditions) {
  // Test with interval = 0 (should always update)
  uorb::SubscriptionInterval<uorb::msg::orb_test> sub0(0, 0);
  orb_pub_t pub = ORB_PUB_INITIALIZER;
  EXPECT_EQ(orb_pub_create(&pub, ORB_ID(orb_test)), ORB_OK);
  ASSERT_NE(pub._handle, nullptr);

  orb_test_s data{};
  data.val = 1;
  ASSERT_EQ(orb_pub_publish(pub, &data), ORB_OK);
  EXPECT_TRUE(sub0.Updated());

  // Test with very large interval (should throttle)
  uorb::SubscriptionInterval<uorb::msg::orb_test> sub_large(1000000, 0);  // 1 second
  data.val = 2;
  ASSERT_EQ(orb_pub_publish(pub, &data), ORB_OK);
  // May or may not update depending on timing, but should not crash

  orb_pub_destroy(&pub);
}

TEST_F(UnitTest, topic_status_counter_saturation) {
  constexpr int kManyHandles = 300;
  constexpr uint16_t kMaxTrackedHandles = 127;

  // Capture counts before creating handles
  orb_status before{};
  ASSERT_EQ(orb_get_topic_status(ORB_ID(orb_test), 0, &before), ORB_OK);

  std::vector<orb_pub_t> pubs(kManyHandles, ORB_PUB_INITIALIZER);
  for (int i = 0; i < kManyHandles; ++i) {
    EXPECT_EQ(orb_pub_create(&pubs[i], ORB_ID(orb_test)), ORB_OK);
    ASSERT_NE(pubs[i]._handle, nullptr);
  }

  std::vector<orb_sub_t> subs(kManyHandles, ORB_SUB_INITIALIZER);
  for (int i = 0; i < kManyHandles; ++i) {
    EXPECT_EQ(orb_sub_create(&subs[i], ORB_ID(orb_test)), ORB_OK);
    ASSERT_NE(subs[i]._handle, nullptr);
  }

  orb_status after{};
  ASSERT_EQ(orb_get_topic_status(ORB_ID(orb_test), 0, &after), ORB_OK);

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
    orb_sub_destroy(&sub);
  }
  for (auto &pub : pubs) {
    orb_pub_destroy(&pub);
  }
}

TEST_F(UnitTest, orb_exists_returns_true_after_publish) {
  orb_pub_t pub = ORB_PUB_INITIALIZER;
  EXPECT_EQ(orb_pub_create(&pub, ORB_ID(orb_test)), ORB_OK);
  ASSERT_NE(pub._handle, nullptr);

  orb_test_s data{};
  data.val = 42;
  ASSERT_EQ(orb_pub_publish(pub, &data), ORB_OK);

  // Topic exists because there is an active publisher
  EXPECT_TRUE(orb_exists(ORB_ID(orb_test), 0));

  orb_pub_destroy(&pub);

  // After destroying the publisher, publisher_count drops to 0
  EXPECT_FALSE(orb_exists(ORB_ID(orb_test), 0));
}

TEST_F(UnitTest, orb_group_count_reports_correct_count) {
  orb_pub_t pubs[3] = {ORB_PUB_INITIALIZER, ORB_PUB_INITIALIZER,
                                ORB_PUB_INITIALIZER};
  unsigned instances[3]{};

  for (int i = 0; i < 3; ++i) {
    EXPECT_EQ(orb_pub_create_multi(&pubs[i], ORB_ID(orb_test_medium), &instances[i]), ORB_OK);
    EXPECT_EQ(instances[i], i);
  }

  EXPECT_EQ(orb_group_count(ORB_ID(orb_test_medium)), 3U);

  // Destroy one publisher
  orb_pub_destroy(&pubs[0]);
  EXPECT_EQ(orb_group_count(ORB_ID(orb_test_medium)), 2U);

  // Destroy remaining publishers
  orb_pub_destroy(&pubs[1]);
  orb_pub_destroy(&pubs[2]);
  EXPECT_EQ(orb_group_count(ORB_ID(orb_test_medium)), 0U);
}

TEST_F(UnitTest, orb_get_topic_status_reports_fields) {
  orb_pub_t pub = ORB_PUB_INITIALIZER;
  EXPECT_EQ(orb_pub_create(&pub, ORB_ID(orb_test)), ORB_OK);
  ASSERT_NE(pub._handle, nullptr);

  orb_sub_t sub = ORB_SUB_INITIALIZER;
  EXPECT_EQ(orb_sub_create(&sub, ORB_ID(orb_test)), ORB_OK);
  ASSERT_NE(sub._handle, nullptr);

  orb_test_s data{};
  data.val = 77;
  ASSERT_EQ(orb_pub_publish(pub, &data), ORB_OK);

  orb_status status{};
  ASSERT_EQ(orb_get_topic_status(ORB_ID(orb_test), 0, &status), ORB_OK);
  EXPECT_GE(status.publisher_count, 1);
  EXPECT_GE(status.subscriber_count, 1);
  EXPECT_GT(status.queue_size, 0);

  // Non-existent instance should return ORB_ERR_NO_ENTRY
  orb_status status2{};
  EXPECT_EQ(orb_get_topic_status(ORB_ID(orb_test), 3, &status2), ORB_ERR_NO_ENTRY);

  orb_sub_destroy(&sub);
  orb_pub_destroy(&pub);
}

TEST_F(UnitTest, publication_multi_wrapper_publishes_and_reports_instance) {
  // --- PublicationMultiData with embedded message storage ---
  uorb::PublicationMultiData<uorb::msg::orb_test_medium> pub_data;
  pub_data.data().val = 42;
  ASSERT_EQ(pub_data.Publish(), ORB_OK);
  ASSERT_LE(pub_data.instance(), ORB_MULTI_MAX_INSTANCES - 1);

  // Subscribe to the same instance and verify end-to-end delivery.
  orb_sub_t sub_data = ORB_SUB_INITIALIZER;
  ASSERT_EQ(orb_sub_create_multi(&sub_data, ORB_ID(orb_test_medium),
                                        pub_data.instance()),
            ORB_OK);
  ASSERT_NE(sub_data._handle, nullptr);

  // Drain the initial publish so the next publish is a fresh update.
  orb_test_medium_s recv{};
  if (orb_sub_check_update(sub_data)) {
    ASSERT_EQ(orb_sub_copy(sub_data, &recv), ORB_OK);
  }

  pub_data.data().val = 4242;
  ASSERT_EQ(pub_data.Publish(), ORB_OK);
  ASSERT_TRUE(orb_sub_check_update(sub_data));
  ASSERT_EQ(orb_sub_copy(sub_data, &recv), ORB_OK);
  EXPECT_EQ(recv.val, 4242);
  orb_sub_destroy(&sub_data);

  // --- PublicationMulti without embedded data (external data) ---
  uorb::PublicationMulti<uorb::msg::orb_test_medium> pub_ext;
  orb_test_medium_s ext{};
  ext.val = 99;
  ASSERT_EQ(pub_ext.Publish(ext), ORB_OK);
  ASSERT_LE(pub_ext.instance(), ORB_MULTI_MAX_INSTANCES - 1);

  orb_sub_t sub_ext = ORB_SUB_INITIALIZER;
  ASSERT_EQ(orb_sub_create_multi(&sub_ext, ORB_ID(orb_test_medium),
                                        pub_ext.instance()),
            ORB_OK);
  ASSERT_NE(sub_ext._handle, nullptr);

  // Drain the initial publish.
  if (orb_sub_check_update(sub_ext)) {
    ASSERT_EQ(orb_sub_copy(sub_ext, &recv), ORB_OK);
  }

  ext.val = 9999;
  ASSERT_EQ(pub_ext.Publish(ext), ORB_OK);
  ASSERT_TRUE(orb_sub_check_update(sub_ext));
  ASSERT_EQ(orb_sub_copy(sub_ext, &recv), ORB_OK);
  EXPECT_EQ(recv.val, 9999);
  orb_sub_destroy(&sub_ext);
}

TEST_F(UnitTest, subscription_interval_throttle_behavior) {
  uorb::SubscriptionInterval<uorb::msg::orb_test> sub(100000, 0);  // 100ms interval

  orb_pub_t pub = ORB_PUB_INITIALIZER;
  EXPECT_EQ(orb_pub_create(&pub, ORB_ID(orb_test)), ORB_OK);
  ASSERT_NE(pub._handle, nullptr);

  orb_test_s data{};
  orb_test_s dst{};

  // First publish and update (last_update_ = 0, so interval check passes)
  data.val = 55;
  ASSERT_EQ(orb_pub_publish(pub, &data), ORB_OK);
  EXPECT_TRUE(sub.Updated());
  EXPECT_TRUE(sub.Update(&dst));
  EXPECT_EQ(dst.val, 55);

  // After first Update with last_update_=0, CalculateNextUpdateTime sets
  // last_update_ to (now - interval), so the next Updated() still passes.
  // Consume this update as well to properly anchor last_update_.
  data.val = 56;
  ASSERT_EQ(orb_pub_publish(pub, &data), ORB_OK);
  EXPECT_TRUE(sub.Updated());
  EXPECT_TRUE(sub.Update(&dst));
  EXPECT_EQ(dst.val, 56);

  // Now last_update_ is anchored to the second Update time.
  // Publish new data but throttle should prevent immediate update.
  data.val = 57;
  ASSERT_EQ(orb_pub_publish(pub, &data), ORB_OK);
  EXPECT_FALSE(sub.Updated());

  // After sleeping past the interval, Updated() should return true
  usleep(110 * 1000);  // 110ms > 100ms interval
  EXPECT_TRUE(sub.Updated());

  // And Update should now succeed with the new value
  EXPECT_TRUE(sub.Update(&dst));
  EXPECT_EQ(dst.val, 57);

  orb_pub_destroy(&pub);
}

TEST_F(UnitTest, subscription_interval_runtime_change) {
  uorb::SubscriptionInterval<uorb::msg::orb_test> sub(1000000, 0);  // 1s interval

  orb_pub_t pub = ORB_PUB_INITIALIZER;
  EXPECT_EQ(orb_pub_create(&pub, ORB_ID(orb_test)), ORB_OK);
  ASSERT_NE(pub._handle, nullptr);

  orb_test_s data{};
  orb_test_s dst{};

  // First publish and update (last_update_ = 0)
  data.val = 1;
  ASSERT_EQ(orb_pub_publish(pub, &data), ORB_OK);
  EXPECT_TRUE(sub.Updated());
  EXPECT_TRUE(sub.Update(&dst));
  EXPECT_EQ(dst.val, 1);

  // Second publish and update (still passes due to CalculateNextUpdateTime
  // starting from last_update_=0; anchors last_update_ properly).
  data.val = 2;
  ASSERT_EQ(orb_pub_publish(pub, &data), ORB_OK);
  EXPECT_TRUE(sub.Updated());
  EXPECT_TRUE(sub.Update(&dst));
  EXPECT_EQ(dst.val, 2);

  // Publish new data but 1s interval should now throttle
  data.val = 3;
  ASSERT_EQ(orb_pub_publish(pub, &data), ORB_OK);
  EXPECT_FALSE(sub.Updated());

  // Disable throttling at runtime
  sub.set_interval_us(0);
  EXPECT_TRUE(sub.Updated());

  orb_pub_destroy(&pub);
}

TEST_F(UnitTest, publish_once_without_subscribers) {
  orb_test_s data{};
  data.val = 88;

  // Publish without any subscribers - should still succeed
  EXPECT_EQ(orb_pub_publish_once(ORB_ID(orb_test), &data), ORB_OK);

  // Create a subscriber
  orb_sub_t sub = ORB_SUB_INITIALIZER;
  EXPECT_EQ(orb_sub_create(&sub, ORB_ID(orb_test)), ORB_OK);
  ASSERT_NE(sub._handle, nullptr);

  // copy_once should retrieve the published data
  orb_test_s buffer{};
  EXPECT_EQ(orb_sub_copy_once(ORB_ID(orb_test), &buffer), ORB_OK);
  EXPECT_EQ(buffer.val, 88);

  orb_sub_destroy(&sub);
}

TEST_F(UnitTest, copy_once_on_never_published_topic) {
  UORB_TEST_TOPIC(never_published_topic, "orb_never_published_test", orb_test_large_s, 1,
                  ORB_DURABILITY_DURABLE);
  orb_test_large_s buffer{};
  buffer.val = 12345;  // Set non-zero to detect if overwritten

  // Call copy_once on a topic that has never been published.
  // Should not crash. Returns ORB_ERR_NO_ENTRY since no data has been published.
  orb_err result = orb_sub_copy_once(&never_published_topic, &buffer);
  EXPECT_EQ(result, ORB_ERR_NO_ENTRY);
}

TEST_F(UnitTest, orb_strerror_and_no_entry_semantics) {
  EXPECT_STREQ(orb_strerror(ORB_OK), "OK");
  EXPECT_NE(orb_strerror(ORB_ERR_INVALID), nullptr);
  EXPECT_NE(orb_strerror(ORB_ERR_NO_MEM), nullptr);
  EXPECT_NE(orb_strerror(ORB_ERR_BUSY), nullptr);
  EXPECT_NE(orb_strerror(ORB_ERR_EXIST), nullptr);
  EXPECT_NE(orb_strerror(ORB_ERR_NO_ENTRY), nullptr);
  EXPECT_NE(orb_strerror(ORB_ERR_SIZE), nullptr);
  // -7 is an unnamed value within the C++14 representable range [-8, 7] of orb_err,
  // exercising the default branch without triggering UBSan -fsanitize=enum.
  EXPECT_STREQ(orb_strerror(static_cast<orb_err>(-7)), "Unknown error");

  UORB_TEST_TOPIC(empty_topic, "orb_empty_copy_test", orb_test_s, 1, ORB_DURABILITY_DURABLE);
  orb_sub_t sub = ORB_SUB_INITIALIZER;
  ASSERT_EQ(orb_sub_create(&sub, &empty_topic), ORB_OK);
  orb_test_s buf{};
  EXPECT_EQ(orb_sub_copy(sub, &buf), ORB_ERR_NO_ENTRY);
  orb_sub_destroy(&sub);
}

TEST_F(UnitTest, volatile_topic_skips_historical_samples_and_rejects_copy_once) {
  UORB_TEST_TOPIC(volatile_topic, "orb_volatile_test", orb_test_s, 4, ORB_DURABILITY_VOLATILE);

  orb_pub_t pub = ORB_PUB_INITIALIZER;
  ASSERT_EQ(orb_pub_create(&pub, &volatile_topic), ORB_OK);

  // Publish before any subscriber exists.
  orb_test_s sent{};
  sent.val = 100;
  ASSERT_EQ(orb_pub_publish(pub, &sent), ORB_OK);

  // copy_once on a volatile topic must return ORB_ERR_NO_ENTRY.
  orb_test_s recv{};
  recv.val = -1;
  EXPECT_EQ(orb_sub_copy_once(&volatile_topic, &recv), ORB_ERR_NO_ENTRY);
  EXPECT_EQ(recv.val, -1);

  // Late subscriber must NOT see historical publication as an update.
  orb_sub_t sub = ORB_SUB_INITIALIZER;
  ASSERT_EQ(orb_sub_create(&sub, &volatile_topic), ORB_OK);
  EXPECT_FALSE(orb_sub_check_update(sub));

  // New publication after subscribing must be visible and delivered.
  sent.val = 200;
  ASSERT_EQ(orb_pub_publish(pub, &sent), ORB_OK);
  EXPECT_TRUE(orb_sub_check_update(sub));
  ASSERT_EQ(orb_sub_copy(sub, &recv), ORB_OK);
  EXPECT_EQ(recv.val, 200);
  EXPECT_FALSE(orb_sub_check_update(sub));

  orb_sub_destroy(&sub);
  orb_pub_destroy(&pub);
}

TEST_F(UnitTest, concurrent_lookup_exists_and_lifecycle) {
  constexpr int kIterations = 200;
  std::atomic<bool> stop{false};

  std::thread pub_thread([&]() {
    orb_test_s msg{};
    for (int i = 0; i < kIterations; ++i) {
      orb_pub_t pub = ORB_PUB_INITIALIZER;
      ASSERT_EQ(orb_pub_create(&pub, ORB_ID(orb_test)), ORB_OK);
      msg.val = i;
      EXPECT_EQ(orb_pub_publish(pub, &msg), ORB_OK);
      orb_pub_destroy(&pub);
    }
    stop.store(true, std::memory_order_release);
  });

  std::thread sub_thread([&]() {
    orb_test_s msg{};
    while (!stop.load(std::memory_order_acquire)) {
      orb_sub_t sub = ORB_SUB_INITIALIZER;
      ASSERT_EQ(orb_sub_create(&sub, ORB_ID(orb_test)), ORB_OK);
      if (orb_sub_check_update(sub)) {
        EXPECT_EQ(orb_sub_copy(sub, &msg), ORB_OK);
      }
      orb_sub_destroy(&sub);
    }
  });

  std::thread status_thread([&]() {
    while (!stop.load(std::memory_order_acquire)) {
      (void)orb_exists(ORB_ID(orb_test), 0);
      (void)orb_group_count(ORB_ID(orb_test));
      orb_status status{};
      (void)orb_get_topic_status(ORB_ID(orb_test), 0, &status);
    }
  });

  pub_thread.join();
  sub_thread.join();
  status_thread.join();
}

TEST_F(UnitTest, cpp_convenience_publish_copy_and_event_source) {
  orb_test_s sent{};
  sent.val = 7331;
  ASSERT_EQ(uorb::publish<uorb::msg::orb_test>(sent), ORB_OK);

  orb_test_s received{};
  ASSERT_EQ(uorb::copy<uorb::msg::orb_test>(received), ORB_OK);
  EXPECT_EQ(received.val, 7331);

  uorb::Subscription<uorb::msg::orb_test> sub;
  // Drain initial sample
  while (sub.Updated()) {
    sub.Copy(&received);
  }

  uevent_t base = UEVENT_INITIALIZER;
  ASSERT_EQ(uevent_create(&base), UEVENT_OK);
  uevent_source_t src = sub.event_source();
  ASSERT_NE(src._handle, nullptr);
  ASSERT_EQ(uevent_add(&base, &src, 0), UEVENT_OK);

  sent.val = 8442;
  ASSERT_EQ(uorb::publish<uorb::msg::orb_test>(sent), ORB_OK);

  uevent_source_t ready[1] = {UEVENT_SOURCE_INITIALIZER};
  ASSERT_EQ(uevent_loop(&base, ready, 1, 100), 1);
  EXPECT_EQ(ready[0]._handle, src._handle);
  ASSERT_TRUE(sub.Update(&received));
  EXPECT_EQ(received.val, 8442);

  ASSERT_EQ(uevent_remove(&base, &src), UEVENT_OK);
  uevent_destroy(&base);
}

TEST_F(UnitTest, generated_msg_respects_orb_durability_constant) {
  EXPECT_EQ(ORB_ID(orb_test)->o_durability, ORB_DURABILITY_DURABLE);
  EXPECT_EQ(ORB_ID(orb_test_volatile)->o_durability, ORB_DURABILITY_VOLATILE);
  EXPECT_EQ(ORB_ID(orb_test_volatile)->o_queue_size, 4U);

  orb_test_volatile_s sent{};
  sent.val = 11;
  ASSERT_EQ(uorb::publish<uorb::msg::orb_test_volatile>(sent), ORB_OK);

  orb_test_volatile_s recv{};
  EXPECT_EQ(uorb::copy<uorb::msg::orb_test_volatile>(recv), ORB_ERR_NO_ENTRY);

  uorb::Subscription<uorb::msg::orb_test_volatile> sub;
  EXPECT_FALSE(sub.Updated());

  sent.val = 22;
  ASSERT_EQ(uorb::publish<uorb::msg::orb_test_volatile>(sent), ORB_OK);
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
  UORB_TEST_TOPIC(torn_test_topic, "orb_torn_read_test", OddSizePayload, 1,
                  ORB_DURABILITY_DURABLE);

  orb_pub_t pub = ORB_PUB_INITIALIZER;
  ASSERT_EQ(orb_pub_create(&pub, &torn_test_topic), ORB_OK);

  OddSizePayload init{};
  init.seq = 1;
  init.check_xor = 1 ^ 0xA5A5A5A55A5A5A5AULL;
  std::memset(init.bytes, 1, sizeof(init.bytes));
  ASSERT_EQ(orb_pub_publish(pub, &init), ORB_OK);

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
      orb_sub_t sub = ORB_SUB_INITIALIZER;
      ASSERT_EQ(orb_sub_create(&sub, &torn_test_topic), ORB_OK);
      OddSizePayload msg{};
      int reads = 0;
      while (!writers_done.load(std::memory_order_acquire) || reads < 10) {
        if (orb_sub_copy(sub, &msg) == ORB_OK) {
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
      orb_sub_destroy(&sub);
    });
  }

  std::vector<std::thread> writers;
  writers.reserve(kWriters);
  std::atomic<int> published_ok{0};
  for (int w = 0; w < kWriters; ++w) {
    writers.emplace_back([&, w]() {
      OddSizePayload msg{};
      for (int i = 1; i <= kWritesPerThread; ++i) {
        const uint64_t seq = static_cast<uint64_t>(w) * 1000000ULL + static_cast<uint64_t>(i);
        msg.seq = seq;
        msg.check_xor = seq ^ 0xA5A5A5A55A5A5A5AULL;
        std::memset(msg.bytes, static_cast<int>(seq & 0xFFu), sizeof(msg.bytes));
        const orb_err err = orb_pub_publish(pub, &msg);
        ASSERT_TRUE(err == ORB_OK || err == ORB_ERR_BUSY);
        if (err == ORB_OK) {
          published_ok.fetch_add(1, std::memory_order_relaxed);
        }
      }
    });
  }

  for (auto &t : writers) t.join();
  writers_done.store(true, std::memory_order_release);
  for (auto &t : readers) t.join();

  ASSERT_EQ(torn_count.load(), 0);
  ASSERT_GT(published_ok.load(), 0);
  ASSERT_GT(total_reads.load(), 0);
  orb_pub_destroy(&pub);
}

TEST_F(UnitTest, lock_free_copy_queued_zero_extra_slots_and_preemption_skip) {
  UORB_TEST_TOPIC(queued_topic, "orb_lock_free_q4_test", orb_test_s, 4, ORB_DURABILITY_DURABLE);

  orb_pub_t pub = ORB_PUB_INITIALIZER;
  orb_sub_t sub = ORB_SUB_INITIALIZER;
  ASSERT_EQ(orb_pub_create(&pub, &queued_topic), ORB_OK);
  ASSERT_EQ(orb_sub_create(&sub, &queued_topic), ORB_OK);

  auto *node = uorb::DeviceMaster::get_instance().GetDeviceNode(queued_topic, 0);
  ASSERT_NE(node, nullptr);
  // queue_size >= 2 uses zero extra physical slots and 0 B per-slot metadata.
  ASSERT_EQ(physical_slots(*node), 4u);

  // Fill all 4 logical slots; verify full depth when writer is idle.
  for (int i = 10; i < 14; ++i) {
    orb_test_s msg{};
    msg.val = i;
    ASSERT_EQ(orb_pub_publish(pub, &msg), ORB_OK);
  }
  for (int i = 10; i < 14; ++i) {
    orb_test_s got{};
    ASSERT_EQ(orb_sub_copy(sub, &got), ORB_OK);
    ASSERT_EQ(got.val, i);
  }

  // Publish 4 more items (20..23), then simulate a low-priority writer preempted
  // mid-Publish of the 5th item (overwriting oldest slot holding 20).
  for (int i = 20; i < 24; ++i) {
    orb_test_s msg{};
    msg.val = i;
    ASSERT_EQ(orb_pub_publish(pub, &msg), ORB_OK);
  }
  simulate_in_progress_write(*node);

  // Concurrent writer colliding with the simulated in-progress writer fails fast with ORB_ERR_BUSY.
  orb_test_s busy_msg{};
  busy_msg.val = 77;
  ASSERT_EQ(orb_pub_publish(pub, &busy_msg), ORB_ERR_BUSY);

  // A high-priority reader preempting the writer must NOT livelock: it skips
  // the in-progress oldest slot (20) and cleanly reads 21, 22, 23.
  orb_test_s got{};
  ASSERT_EQ(orb_sub_copy(sub, &got), ORB_OK);
  ASSERT_EQ(got.val, 21);
  ASSERT_EQ(orb_sub_copy(sub, &got), ORB_OK);
  ASSERT_EQ(got.val, 22);
  ASSERT_EQ(orb_sub_copy(sub, &got), ORB_OK);
  ASSERT_EQ(got.val, 23);

  // Clear simulated writer and verify normal publish/copy resumes cleanly.
  clear_in_progress_write(*node);
  orb_test_s final_msg{};
  final_msg.val = 99;
  ASSERT_EQ(orb_pub_publish(pub, &final_msg), ORB_OK);
  ASSERT_EQ(orb_sub_copy(sub, &got), ORB_OK);
  ASSERT_EQ(got.val, 99);

  orb_sub_destroy(&sub);
  orb_pub_destroy(&pub);
}

TEST_F(UnitTest, topic_enumeration_and_last_publish_time_us) {
  UORB_TEST_TOPIC(enum_topic_a, "orb_enum_test_a", orb_test_s, 2, ORB_DURABILITY_DURABLE);
  UORB_TEST_TOPIC(enum_topic_b, "orb_enum_test_b", orb_test_s, 1, ORB_DURABILITY_VOLATILE);

  // Null visitor returns 0 cleanly.
  EXPECT_EQ(orb_for_each_topic(nullptr, nullptr), 0u);

  orb_sub_t sub_a = ORB_SUB_INITIALIZER;
  ASSERT_EQ(orb_sub_create(&sub_a, &enum_topic_a), ORB_OK);

  // Before first publish, last_publish_time_us must be 0.
  orb_status st_before{};
  ASSERT_EQ(orb_get_topic_status(&enum_topic_a, 0, &st_before), ORB_OK);
  EXPECT_EQ(st_before.last_publish_time_us, 0u);

  const orb_abstime_us t_before = orb_absolute_time_us();
  orb_pub_t pub_a = ORB_PUB_INITIALIZER;
  ASSERT_EQ(orb_pub_create(&pub_a, &enum_topic_a), ORB_OK);
  orb_test_s msg{};
  msg.val = 7;
  ASSERT_EQ(orb_pub_publish(pub_a, &msg), ORB_OK);
  const orb_abstime_us t_after = orb_absolute_time_us();

  orb_status st_after{};
  ASSERT_EQ(orb_get_topic_status(&enum_topic_a, 0, &st_after), ORB_OK);
#if UORB_ENABLE_PUBLISH_TIMESTAMP
  ASSERT_GE(st_after.last_publish_time_us, t_before);
  ASSERT_LE(st_after.last_publish_time_us, t_after);
#else
  (void)t_before;
  (void)t_after;
  ASSERT_EQ(st_after.last_publish_time_us, 0u);
#endif

  // Create second topic and verify orb_for_each_topic visits both with accurate snapshots,
  // and safely allows calling other uORB APIs inside the visitor (no DeviceMaster::lock_ held).
  orb_pub_t pub_b = ORB_PUB_INITIALIZER;
  ASSERT_EQ(orb_pub_create(&pub_b, &enum_topic_b), ORB_OK);

  struct VisitCtx {
    const orb_metadata *meta_a;
    const orb_metadata *meta_b;
    bool found_a{false};
    bool found_b{false};
    uint64_t a_last_pub{0};
    size_t stop_after{0};
    size_t count{0};
  } ctx{&enum_topic_a, &enum_topic_b, false, false, 0, 0, 0};

  const size_t total = orb_for_each_topic(
      [](const orb_metadata *meta, unsigned int instance, const orb_status *status,
         void *user_ctx) -> bool {
        auto *c = static_cast<VisitCtx *>(user_ctx);
        ++c->count;
        // Reentrant uORB introspection call inside visitor must not deadlock.
        orb_status check{};
        EXPECT_EQ(orb_get_topic_status(meta, instance, &check), ORB_OK);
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
  const size_t early = orb_for_each_topic(
      [](const orb_metadata *, unsigned int, const orb_status *, void *user_ctx) -> bool {
        auto *c = static_cast<VisitCtx *>(user_ctx);
        ++c->count;
        return c->count < c->stop_after;
      },
      &ctx);
  EXPECT_EQ(early, 1u);

  // Compile-time FNV-1a o_name_hash populated by ORB_DEFINE.
  static_assert(uorb::topic_hash("orb_test") != 0u, "FNV-1a hash should be non-zero");
  EXPECT_EQ(ORB_ID(orb_test)->o_name_hash, uorb::topic_hash("orb_test"));
  EXPECT_EQ(ORB_ID(orb_test_medium)->o_name_hash, uorb::topic_hash("orb_test_medium"));
  EXPECT_NE(ORB_ID(orb_test)->o_name_hash, ORB_ID(orb_test_medium)->o_name_hash);

  orb_sub_destroy(&sub_a);
  orb_pub_destroy(&pub_a);
  orb_pub_destroy(&pub_b);
}

TEST_F(UnitTest, custom_allocator_and_zero_heap_preallocate) {
  UORB_TEST_TOPIC(prealloc_topic, "orb_prealloc_test", orb_test_s, 2, ORB_DURABILITY_DURABLE);

  // Half-NULL allocator hooks must be rejected.
  auto dummy_alloc = [](size_t n) -> void * { return std::malloc(n); };
  auto dummy_free = [](void *p) { std::free(p); };
  EXPECT_EQ(orb_set_allocator(dummy_alloc, nullptr), ORB_ERR_INVALID);
  EXPECT_EQ(orb_set_allocator(nullptr, dummy_free), ORB_ERR_INVALID);

  // Invalid preallocate arguments rejected.
  EXPECT_EQ(orb_topic_preallocate(nullptr, 0), ORB_ERR_INVALID);
  EXPECT_EQ(orb_topic_preallocate(&prealloc_topic, ORB_MULTI_MAX_INSTANCES), ORB_ERR_INVALID);

  // Install counting allocator.
  static std::atomic<int> alloc_calls{0};
  static std::atomic<int> free_calls{0};
  alloc_calls.store(0);
  free_calls.store(0);

  ASSERT_EQ(orb_set_allocator(
                [](size_t n) -> void * {
                  alloc_calls.fetch_add(1, std::memory_order_relaxed);
                  return std::malloc(n);
                },
                [](void *p) {
                  free_calls.fetch_add(1, std::memory_order_relaxed);
                  std::free(p);
                }),
            ORB_OK);

  // Pre-allocate DeviceNode + trailing ring buffer in a single contiguous allocation.
  ASSERT_EQ(orb_topic_preallocate(&prealloc_topic, 0), ORB_OK);
  ASSERT_EQ(alloc_calls.load(), 1);

  // Second preallocate is idempotent (0 new allocations).
  ASSERT_EQ(orb_topic_preallocate(&prealloc_topic, 0), ORB_OK);
  ASSERT_EQ(alloc_calls.load(), 1);

  orb_pub_t pub = ORB_PUB_INITIALIZER;
  ASSERT_EQ(orb_pub_create(&pub, &prealloc_topic), ORB_OK);
  orb_sub_t sub = ORB_SUB_INITIALIZER;
  ASSERT_EQ(orb_sub_create(&sub, &prealloc_topic), ORB_OK);
  ASSERT_EQ(alloc_calls.load(), 2);  // +1 for ReceiverLocal

  // Hot path: Publish() and Copy() must perform ZERO allocations.
  const int allocs_before_hot_path = alloc_calls.load();
  for (int i = 1; i <= 10; ++i) {
    orb_test_s m{};
    m.val = i;
    ASSERT_EQ(orb_pub_publish(pub, &m), ORB_OK);
    orb_test_s out{};
    ASSERT_EQ(orb_sub_copy(sub, &out), ORB_OK);
    ASSERT_EQ(out.val, i);
  }
  ASSERT_EQ(alloc_calls.load(), allocs_before_hot_path);

  // Destroy subscriber before restoring default allocator so free_calls matches.
  orb_sub_destroy(&sub);
  ASSERT_EQ(free_calls.load(), 1);
  orb_pub_destroy(&pub);

  // Restore default allocator.
  ASSERT_EQ(orb_set_allocator(nullptr, nullptr), ORB_OK);
}

TEST_F(UnitTest, publication_value_type_and_advertise) {
  static_assert(std::is_same<uorb::Publication<uorb::msg::orb_test>::ValueType, orb_test_s>::value,
                "Publication::ValueType must be publicly accessible");
  static_assert(std::is_same<uorb::PublicationData<uorb::msg::orb_test>::ValueType, orb_test_s>::value,
                "PublicationData::ValueType must be publicly accessible");
  static_assert(std::is_same<uorb::PublicationMulti<uorb::msg::orb_test>::ValueType, orb_test_s>::value,
                "PublicationMulti::ValueType must be publicly accessible");
  static_assert(std::is_same<uorb::PublicationMultiData<uorb::msg::orb_test>::ValueType, orb_test_s>::value,
                "PublicationMultiData::ValueType must be publicly accessible");

  orb_status before{};
  orb_get_topic_status(ORB_ID(orb_test), 0, &before);

  {
    uorb::Publication<uorb::msg::orb_test> pub;
    ASSERT_EQ(pub.Advertise(), ORB_OK);
    ASSERT_EQ(pub.Advertise(), ORB_OK);  // idempotent
    ASSERT_NE(pub.handle()._handle, nullptr);

    orb_status after{};
    ASSERT_EQ(orb_get_topic_status(ORB_ID(orb_test), 0, &after), ORB_OK);
    EXPECT_EQ(after.publisher_count, before.publisher_count + 1);
  }

  {
    uorb::PublicationMulti<uorb::msg::orb_test> pub_m;
    ASSERT_EQ(pub_m.Advertise(), ORB_OK);
    ASSERT_EQ(pub_m.Advertise(), ORB_OK);  // idempotent
    ASSERT_NE(pub_m.handle()._handle, nullptr);
    EXPECT_LT(pub_m.instance(), static_cast<unsigned>(ORB_MULTI_MAX_INSTANCES));
  }
}

TEST_F(UnitTest, non_pow2_queue_exact_capacity_and_overflow) {
  static const uint16_t kDepths[] = {3, 5, 6, 10};
  static orb_instance_slot_t topics_instances[4][ORB_MULTI_MAX_INSTANCES]{};
  static const struct orb_metadata topics[] = {
      {"orb_nonpow2_q3", "", topics_instances[0], uorb::topic_hash("orb_nonpow2_q3"),
       sizeof(orb_test_s), 0, 3, ORB_DURABILITY_DURABLE, ORB_MULTI_MAX_INSTANCES},
      {"orb_nonpow2_q5", "", topics_instances[1], uorb::topic_hash("orb_nonpow2_q5"),
       sizeof(orb_test_s), 0, 5, ORB_DURABILITY_DURABLE, ORB_MULTI_MAX_INSTANCES},
      {"orb_nonpow2_q6", "", topics_instances[2], uorb::topic_hash("orb_nonpow2_q6"),
       sizeof(orb_test_s), 0, 6, ORB_DURABILITY_DURABLE, ORB_MULTI_MAX_INSTANCES},
      {"orb_nonpow2_q10", "", topics_instances[3], uorb::topic_hash("orb_nonpow2_q10"),
       sizeof(orb_test_s), 0, 10, ORB_DURABILITY_DURABLE, ORB_MULTI_MAX_INSTANCES},
  };

  for (size_t idx = 0; idx < sizeof(kDepths) / sizeof(kDepths[0]); ++idx) {
    const uint16_t q = kDepths[idx];
    const orb_metadata &meta = topics[idx];

    orb_pub_t pub = ORB_PUB_INITIALIZER;
    orb_sub_t sub = ORB_SUB_INITIALIZER;
    ASSERT_EQ(orb_pub_create(&pub, &meta), ORB_OK);
    ASSERT_EQ(orb_sub_create(&sub, &meta), ORB_OK);

    auto *node = uorb::DeviceMaster::get_instance().GetDeviceNode(meta, 0);
    ASSERT_NE(node, nullptr);
    ASSERT_EQ(physical_slots(*node), static_cast<uint32_t>(q));
    ASSERT_GT(gen_mod(*node), 0u);
    ASSERT_EQ(gen_mod(*node) % q, 0u);

    orb_status st{};
    ASSERT_EQ(orb_get_topic_status(&meta, 0, &st), ORB_OK);
    ASSERT_EQ(st.queue_size, q);

    // Exact FIFO across full depth q.
    for (int v = 1; v <= q; ++v) {
      orb_test_s msg{};
      msg.val = v;
      ASSERT_EQ(orb_pub_publish(pub, &msg), ORB_OK);
    }
    for (int v = 1; v <= q; ++v) {
      ASSERT_TRUE(orb_sub_check_update(sub));
      orb_test_s got{};
      ASSERT_EQ(orb_sub_copy(sub, &got), ORB_OK);
      ASSERT_EQ(got.val, v);
    }
    ASSERT_FALSE(orb_sub_check_update(sub));

    // Caught-up copy must still return the latest sample.
    orb_test_s caught_up{};
    ASSERT_EQ(orb_sub_copy(sub, &caught_up), ORB_OK);
    ASSERT_EQ(caught_up.val, q);

    // Overflow by 3 retains the exact newest q samples (overflow_by .. q + overflow_by - 1).
    const int overflow_by = 3;
    for (int v = 100; v < 100 + q + overflow_by; ++v) {
      orb_test_s msg{};
      msg.val = v;
      ASSERT_EQ(orb_pub_publish(pub, &msg), ORB_OK);
    }
    for (int i = 0; i < q; ++i) {
      ASSERT_TRUE(orb_sub_check_update(sub));
      orb_test_s got{};
      ASSERT_EQ(orb_sub_copy(sub, &got), ORB_OK);
      ASSERT_EQ(got.val, 100 + overflow_by + i);
    }
    ASSERT_FALSE(orb_sub_check_update(sub));

    // orb_sub_copy_once reads latest sample cleanly on non-pow2 queue.
    orb_test_s once{};
    ASSERT_EQ(orb_sub_copy_once(&meta, &once), ORB_OK);
    ASSERT_EQ(once.val, 100 + q + overflow_by - 1);

    orb_sub_destroy(&sub);
    orb_pub_destroy(&pub);
  }
}

TEST_F(UnitTest, non_pow2_queue_wrap_around) {
  static orb_instance_slot_t wrap_instances[2][ORB_MULTI_MAX_INSTANCES]{};
  static const struct orb_metadata topics[] = {
      {"orb_nonpow2_wrap_q3", "", wrap_instances[0], uorb::topic_hash("orb_nonpow2_wrap_q3"),
       sizeof(orb_test_s), 0, 3, ORB_DURABILITY_DURABLE, ORB_MULTI_MAX_INSTANCES},
      {"orb_nonpow2_wrap_q5", "", wrap_instances[1], uorb::topic_hash("orb_nonpow2_wrap_q5"),
       sizeof(orb_test_s), 0, 5, ORB_DURABILITY_DURABLE, ORB_MULTI_MAX_INSTANCES},
  };

  for (const auto &meta : topics) {
    orb_pub_t pub = ORB_PUB_INITIALIZER;
    orb_sub_t sub = ORB_SUB_INITIALIZER;
    ASSERT_EQ(orb_pub_create(&pub, &meta), ORB_OK);
    ASSERT_EQ(orb_sub_create(&sub, &meta), ORB_OK);

    orb_test_s init_msg{};
    init_msg.val = 1;
    ASSERT_EQ(orb_pub_publish(pub, &init_msg), ORB_OK);

    auto *node = uorb::DeviceMaster::get_instance().GetDeviceNode(meta, 0);
    ASSERT_NE(node, nullptr);
    const uint32_t mod = gen_mod(*node);
    ASSERT_GT(mod, static_cast<uint32_t>(meta.o_queue_size) * 2u);

    // Jump generation near gen_mod wrap boundary and drain stale samples.
    set_generation(*node, mod - 2u);
    orb_test_s drain{};
    for (int i = 0; i < meta.o_queue_size + 1; ++i) {
      if (!orb_sub_check_update(sub)) {
        break;
      }
      ASSERT_EQ(orb_sub_copy(sub, &drain), ORB_OK);
    }
    ASSERT_FALSE(orb_sub_check_update(sub));

    // Publish across mod - 2 -> mod - 1 -> 0 -> 1 -> ... -> meta.o_queue_size + 1.
    const int count = meta.o_queue_size + 4;
    for (int i = 0; i < count; ++i) {
      orb_test_s m{};
      m.val = 500 + i;
      ASSERT_EQ(orb_pub_publish(pub, &m), ORB_OK);
    }
    const int skip = count - meta.o_queue_size;
    for (int i = 0; i < meta.o_queue_size; ++i) {
      ASSERT_TRUE(orb_sub_check_update(sub));
      orb_test_s got{};
      ASSERT_EQ(orb_sub_copy(sub, &got), ORB_OK);
      ASSERT_EQ(got.val, 500 + skip + i);
    }
    ASSERT_FALSE(orb_sub_check_update(sub));

    // Caught-up repeat copy across wrap boundary.
    orb_test_s latest{};
    ASSERT_EQ(orb_sub_copy(sub, &latest), ORB_OK);
    ASSERT_EQ(latest.val, 500 + count - 1);

    orb_sub_destroy(&sub);
    orb_pub_destroy(&pub);
  }
}

TEST_F(UnitTest, state_pp_wrap_around_and_multi_writer_stress) {
  UORB_TEST_TOPIC(state_wrap_topic, "orb_state_pp_wrap_test", orb_test_s, 1,
                  ORB_DURABILITY_DURABLE);

  orb_pub_t pub = ORB_PUB_INITIALIZER;
  orb_sub_t sub = ORB_SUB_INITIALIZER;
  ASSERT_EQ(orb_pub_create(&pub, &state_wrap_topic), ORB_OK);
  ASSERT_EQ(orb_sub_create(&sub, &state_wrap_topic), ORB_OK);

  orb_test_s m{};
  m.val = 10;
  ASSERT_EQ(orb_pub_publish(pub, &m), ORB_OK);
  m.val = 11;
  ASSERT_EQ(orb_pub_publish(pub, &m), ORB_OK);
  m.val = 12;
  ASSERT_EQ(orb_pub_publish(pub, &m), ORB_OK);

  auto *node = uorb::DeviceMaster::get_instance().GetDeviceNode(state_wrap_topic, 0);
  ASSERT_NE(node, nullptr);
  ASSERT_EQ(physical_slots(*node), 2u);

  // Set STATE_PP gen to 0x3FFFFFFEu (1 step before 30-bit wrap, where gen must skip 0 -> 1).
  set_generation(*node, 0x3FFFFFFEu);
  orb_test_s got{};
  ASSERT_TRUE(orb_sub_check_update(sub));
  ASSERT_EQ(orb_sub_copy(sub, &got), ORB_OK);
  ASSERT_EQ(got.val, 12);
  ASSERT_FALSE(orb_sub_check_update(sub));

  m.val = 100;
  ASSERT_EQ(orb_pub_publish(pub, &m), ORB_OK);
  ASSERT_TRUE(orb_sub_check_update(sub));
  ASSERT_EQ(orb_sub_copy(sub, &got), ORB_OK);
  ASSERT_EQ(got.val, 100);

  // Wrap past 0x3FFFFFFFu -> 1u (never 0u).
  m.val = 101;
  ASSERT_EQ(orb_pub_publish(pub, &m), ORB_OK);
  ASSERT_TRUE(orb_sub_check_update(sub));
  ASSERT_EQ(orb_sub_copy(sub, &got), ORB_OK);
  ASSERT_EQ(got.val, 101);
  ASSERT_FALSE(orb_sub_check_update(sub));

  orb_test_s once{};
  ASSERT_EQ(orb_sub_copy_once(&state_wrap_topic, &once), ORB_OK);
  ASSERT_EQ(once.val, 101);

  // Deterministic Try-CAS collision check on STATE_PP: in-progress write returns
  // ORB_ERR_BUSY immediately while caught-up readers still read the active slot (101).
  simulate_in_progress_write(*node);
  orb_test_s busy_msg{};
  busy_msg.val = 200;
  ASSERT_EQ(orb_pub_publish(pub, &busy_msg), ORB_ERR_BUSY);
  ASSERT_EQ(orb_sub_copy(sub, &got), ORB_OK);
  ASSERT_EQ(got.val, 101);
  ASSERT_FALSE(orb_sub_check_update(sub));

  clear_in_progress_write(*node);
  orb_test_s ok_msg{};
  ok_msg.val = 201;
  ASSERT_EQ(orb_pub_publish(pub, &ok_msg), ORB_OK);
  ASSERT_TRUE(orb_sub_check_update(sub));
  ASSERT_EQ(orb_sub_copy(sub, &got), ORB_OK);
  ASSERT_EQ(got.val, 201);

  orb_sub_destroy(&sub);
  orb_pub_destroy(&pub);

  // Concurrent multi-writer / multi-reader STATE_PP stress on large odd-sized struct.
  struct OddStatePayload {
    uint64_t seq;
    uint64_t check_xor;
    uint8_t bytes[137];
  };
  UORB_TEST_TOPIC(state_stress_topic, "orb_state_pp_stress_test", OddStatePayload, 1,
                  ORB_DURABILITY_DURABLE);

  orb_pub_t s_pub = ORB_PUB_INITIALIZER;
  ASSERT_EQ(orb_pub_create(&s_pub, &state_stress_topic), ORB_OK);
  OddStatePayload init_p{};
  init_p.seq = 1u;
  init_p.check_xor = 1u ^ 0x5A5A5A5AA5A5A5A5ULL;
  std::memset(init_p.bytes, 1, sizeof(init_p.bytes));
  ASSERT_EQ(orb_pub_publish(s_pub, &init_p), ORB_OK);

  constexpr int kWriters = 2;
  constexpr int kReaders = 4;
  constexpr int kWrites = 2000;
  std::atomic<bool> writers_done{false};
  std::atomic<int> published_ok{0};
  std::atomic<int> total_reads{0};

  std::vector<std::thread> readers;
  readers.reserve(kReaders);
  for (int r = 0; r < kReaders; ++r) {
    readers.emplace_back([&]() {
      orb_sub_t r_sub = ORB_SUB_INITIALIZER;
      ASSERT_EQ(orb_sub_create(&r_sub, &state_stress_topic), ORB_OK);
      OddStatePayload msg{};
      int reads = 0;
      while (!writers_done.load(std::memory_order_acquire) || reads < 10) {
        ASSERT_EQ(orb_sub_copy(r_sub, &msg), ORB_OK);
        ASSERT_EQ(msg.seq ^ 0x5A5A5A5AA5A5A5A5ULL, msg.check_xor);
        const uint8_t eb = static_cast<uint8_t>(msg.seq & 0xFFu);
        for (size_t i = 0; i < sizeof(msg.bytes); ++i) {
          ASSERT_EQ(msg.bytes[i], eb);
        }
        ++reads;
      }
      total_reads.fetch_add(reads, std::memory_order_relaxed);
      orb_sub_destroy(&r_sub);
    });
  }

  std::vector<std::thread> writers;
  writers.reserve(kWriters);
  for (int w = 0; w < kWriters; ++w) {
    writers.emplace_back([&, w]() {
      OddStatePayload msg{};
      for (int i = 1; i <= kWrites; ++i) {
        const uint64_t seq = static_cast<uint64_t>(w) * 100000ULL + static_cast<uint64_t>(i);
        msg.seq = seq;
        msg.check_xor = seq ^ 0x5A5A5A5AA5A5A5A5ULL;
        std::memset(msg.bytes, static_cast<int>(seq & 0xFFu), sizeof(msg.bytes));
        const orb_err err = orb_pub_publish(s_pub, &msg);
        ASSERT_TRUE(err == ORB_OK || err == ORB_ERR_BUSY);
        if (err == ORB_OK) {
          published_ok.fetch_add(1, std::memory_order_relaxed);
        }
      }
    });
  }

  for (auto &t : writers) t.join();
  writers_done.store(true, std::memory_order_release);
  for (auto &t : readers) t.join();

  ASSERT_GT(published_ok.load(), 0);
  ASSERT_GT(total_reads.load(), 0);
  orb_pub_destroy(&s_pub);
}

TEST_F(UnitTest, queue_lock_free_busy_and_multi_writer_stress) {
  struct OddQueuePayload {
    uint64_t seq;
    uint64_t check_xor;
    uint8_t bytes[137];
  };
  static orb_instance_slot_t q_instances[2][ORB_MULTI_MAX_INSTANCES]{};
  static const struct orb_metadata q_topics[] = {
      {"orb_q_lf_pow2_4", "", q_instances[0], uorb::topic_hash("orb_q_lf_pow2_4"),
       sizeof(OddQueuePayload), 0, 4, ORB_DURABILITY_DURABLE, ORB_MULTI_MAX_INSTANCES},
      {"orb_q_lf_nonpow2_5", "", q_instances[1], uorb::topic_hash("orb_q_lf_nonpow2_5"),
       sizeof(OddQueuePayload), 0, 5, ORB_DURABILITY_DURABLE, ORB_MULTI_MAX_INSTANCES},
  };

  for (const auto &meta : q_topics) {
    orb_pub_t pub = ORB_PUB_INITIALIZER;
    orb_sub_t sub = ORB_SUB_INITIALIZER;
    ASSERT_EQ(orb_pub_create(&pub, &meta), ORB_OK);
    ASSERT_EQ(orb_sub_create(&sub, &meta), ORB_OK);

    OddQueuePayload drain{};
    while (orb_sub_check_update(sub)) {
      ASSERT_EQ(orb_sub_copy(sub, &drain), ORB_OK);
    }

    OddQueuePayload init_msg{};
    init_msg.seq = 1u;
    init_msg.check_xor = 1u ^ 0x5A5A5A5AA5A5A5A5ULL;
    std::memset(init_msg.bytes, 1, sizeof(init_msg.bytes));
    ASSERT_EQ(orb_pub_publish(pub, &init_msg), ORB_OK);

    auto *node = uorb::DeviceMaster::get_instance().GetDeviceNode(meta, 0);
    ASSERT_NE(node, nullptr);
    ASSERT_EQ(physical_slots(*node), static_cast<uint32_t>(meta.o_queue_size));

    // Deterministic BUSY + clean read verification while write is in progress.
    struct WriteFlagGuard {
      uorb::DeviceNode *n;
      ~WriteFlagGuard() {
        if (n != nullptr) {
          clear_in_progress_write(*n);
        }
      }
    } write_guard{node};
    simulate_in_progress_write(*node);
    OddQueuePayload busy_msg{};
    busy_msg.seq = 2u;
    busy_msg.check_xor = 2u ^ 0x5A5A5A5AA5A5A5A5ULL;
    std::memset(busy_msg.bytes, 2, sizeof(busy_msg.bytes));
    ASSERT_EQ(orb_pub_publish(pub, &busy_msg), ORB_ERR_BUSY);

    OddQueuePayload got{};
    ASSERT_TRUE(orb_sub_check_update(sub));
    ASSERT_EQ(orb_sub_copy(sub, &got), ORB_OK);
    ASSERT_EQ(got.seq, 1u);
    ASSERT_FALSE(orb_sub_check_update(sub));

    clear_in_progress_write(*node);
    write_guard.n = nullptr;
    ASSERT_EQ(orb_pub_publish(pub, &busy_msg), ORB_OK);
    ASSERT_TRUE(orb_sub_check_update(sub));
    ASSERT_EQ(orb_sub_copy(sub, &got), ORB_OK);
    ASSERT_EQ(got.seq, 2u);

    constexpr int kWriters = 2;
    constexpr int kReaders = 4;
    constexpr int kWrites = 2000;
    std::atomic<bool> writers_done{false};
    std::atomic<int> published_ok{0};
    std::atomic<int> total_reads{0};

    std::vector<std::thread> readers;
    readers.reserve(kReaders);
    for (int r = 0; r < kReaders; ++r) {
      readers.emplace_back([&]() {
        orb_sub_t r_sub = ORB_SUB_INITIALIZER;
        ASSERT_EQ(orb_sub_create(&r_sub, &meta), ORB_OK);
        OddQueuePayload msg{};
        int reads = 0;
        while (!writers_done.load(std::memory_order_acquire) || reads < 10) {
          ASSERT_EQ(orb_sub_copy(r_sub, &msg), ORB_OK);
          ASSERT_EQ(msg.seq ^ 0x5A5A5A5AA5A5A5A5ULL, msg.check_xor);
          const uint8_t eb = static_cast<uint8_t>(msg.seq & 0xFFu);
          for (size_t i = 0; i < sizeof(msg.bytes); ++i) {
            ASSERT_EQ(msg.bytes[i], eb);
          }
          ++reads;
        }
        total_reads.fetch_add(reads, std::memory_order_relaxed);
        orb_sub_destroy(&r_sub);
      });
    }

    std::vector<std::thread> writers;
    writers.reserve(kWriters);
    for (int w = 0; w < kWriters; ++w) {
      writers.emplace_back([&, w]() {
        OddQueuePayload msg{};
        for (int i = 1; i <= kWrites; ++i) {
          const uint64_t seq = static_cast<uint64_t>(w) * 100000ULL + static_cast<uint64_t>(i);
          msg.seq = seq;
          msg.check_xor = seq ^ 0x5A5A5A5AA5A5A5A5ULL;
          std::memset(msg.bytes, static_cast<int>(seq & 0xFFu), sizeof(msg.bytes));
          const orb_err err = orb_pub_publish(pub, &msg);
          ASSERT_TRUE(err == ORB_OK || err == ORB_ERR_BUSY);
          if (err == ORB_OK) {
            published_ok.fetch_add(1, std::memory_order_relaxed);
          }
        }
      });
    }

    for (auto &t : writers) t.join();
    writers_done.store(true, std::memory_order_release);
    for (auto &t : readers) t.join();

    ASSERT_GT(published_ok.load(), 0);
    ASSERT_GT(total_reads.load(), 0);

    orb_sub_destroy(&sub);
    orb_pub_destroy(&pub);
  }
}

TEST_F(UnitTest, single_instance_topic_and_packed_meta_bounds) {
  static orb_instance_slot_t single_instances[4][1]{};
  static const struct orb_metadata single_topics[4] = {
      {"orb_single_inst_0", "", single_instances[0], uorb::topic_hash("orb_single_inst_0"),
       sizeof(orb_test_s), 0, 1, ORB_DURABILITY_DURABLE, 1},
      {"orb_single_inst_1", "", single_instances[1], uorb::topic_hash("orb_single_inst_1"),
       sizeof(orb_test_s), 0, 1, ORB_DURABILITY_DURABLE, 1},
      {"orb_single_inst_2", "", single_instances[2], uorb::topic_hash("orb_single_inst_2"),
       sizeof(orb_test_s), 0, 1, ORB_DURABILITY_DURABLE, 1},
      {"orb_single_inst_3", "", single_instances[3], uorb::topic_hash("orb_single_inst_3"),
       sizeof(orb_test_s), 0, 1, ORB_DURABILITY_DURABLE, 1},
  };
  static orb_instance_slot_t packed_instances[4][ORB_MULTI_MAX_INSTANCES]{};
  static const struct orb_metadata packed_topics[4] = {
      {"orb_packed_meta_0", "", packed_instances[0], uorb::topic_hash("orb_packed_meta_0"),
       sizeof(orb_test_s), 0, 2, ORB_DURABILITY_DURABLE, ORB_MULTI_MAX_INSTANCES},
      {"orb_packed_meta_1", "", packed_instances[1], uorb::topic_hash("orb_packed_meta_1"),
       sizeof(orb_test_s), 0, 2, ORB_DURABILITY_DURABLE, ORB_MULTI_MAX_INSTANCES},
      {"orb_packed_meta_2", "", packed_instances[2], uorb::topic_hash("orb_packed_meta_2"),
       sizeof(orb_test_s), 0, 2, ORB_DURABILITY_DURABLE, ORB_MULTI_MAX_INSTANCES},
      {"orb_packed_meta_3", "", packed_instances[3], uorb::topic_hash("orb_packed_meta_3"),
       sizeof(orb_test_s), 0, 2, ORB_DURABILITY_DURABLE, ORB_MULTI_MAX_INSTANCES},
  };
  static std::atomic<unsigned> run_idx{0};
  const unsigned idx = run_idx.fetch_add(1u, std::memory_order_relaxed) % 4u;

  // 1) o_max_instances == 1 enforces single instance cleanly.
  const orb_metadata &single_meta = single_topics[idx];
  orb_pub_t sp0 = ORB_PUB_INITIALIZER;
  orb_pub_t sp1 = ORB_PUB_INITIALIZER;
  unsigned inst0 = 99u;
  unsigned inst1 = 99u;
  ASSERT_EQ(orb_pub_create_multi(&sp0, &single_meta, &inst0), ORB_OK);
  ASSERT_EQ(inst0, 0u);
  ASSERT_EQ(orb_pub_create_multi(&sp1, &single_meta, &inst1), ORB_ERR_EXIST);
  ASSERT_EQ(sp1._handle, nullptr);

  orb_sub_t bad_sub = ORB_SUB_INITIALIZER;
  ASSERT_EQ(orb_sub_create_multi(&bad_sub, &single_meta, 1u), ORB_ERR_INVALID);
  ASSERT_EQ(orb_topic_preallocate(&single_meta, 1u), ORB_ERR_INVALID);
  ASSERT_FALSE(orb_exists(&single_meta, 1u));
  ASSERT_EQ(orb_group_count(&single_meta), 1u);

  orb_test_s smsg{};
  smsg.val = 55;
  ASSERT_EQ(orb_pub_publish(sp0, &smsg), ORB_OK);
  orb_test_s sgot{};
  ASSERT_EQ(orb_sub_copy_once(&single_meta, &sgot), ORB_OK);
  ASSERT_EQ(sgot.val, 55);
  orb_pub_destroy(&sp0);
  ASSERT_EQ(orb_group_count(&single_meta), 0u);

  // 2) Malformed metadata (null o_instances or zero o_max_instances) fails without crash.
  static orb_instance_slot_t dummy_slot[1]{};
  static const struct orb_metadata null_inst_meta = {
      "orb_malformed_null_inst", "", nullptr, uorb::topic_hash("orb_malformed_null_inst"),
      sizeof(orb_test_s), 0, 1, ORB_DURABILITY_DURABLE, 1};
  static const struct orb_metadata zero_max_meta = {
      "orb_malformed_zero_max", "", dummy_slot, uorb::topic_hash("orb_malformed_zero_max"),
      sizeof(orb_test_s), 0, 1, ORB_DURABILITY_DURABLE, 0};

  for (const orb_metadata *bad_meta : {&null_inst_meta, &zero_max_meta}) {
    orb_pub_t p = ORB_PUB_INITIALIZER;
    orb_sub_t s = ORB_SUB_INITIALIZER;
    unsigned bi = 0u;
    orb_status bst{};
    orb_test_s bm{};
    ASSERT_EQ(orb_pub_create(&p, bad_meta), ORB_ERR_INVALID);
    ASSERT_EQ(orb_pub_create_multi(&p, bad_meta, &bi), ORB_ERR_INVALID);
    ASSERT_EQ(orb_sub_create_multi(&s, bad_meta, 0u), ORB_ERR_INVALID);
    ASSERT_EQ(orb_topic_preallocate(bad_meta, 0u), ORB_ERR_INVALID);
    ASSERT_FALSE(orb_exists(bad_meta, 0u));
    ASSERT_EQ(orb_group_count(bad_meta), 0u);
    ASSERT_EQ(orb_get_topic_status(bad_meta, 0u, &bst), ORB_ERR_NO_ENTRY);
    ASSERT_EQ(orb_pub_publish_once(bad_meta, &bm), ORB_ERR_INVALID);
    ASSERT_EQ(orb_sub_copy_once(bad_meta, &bm), ORB_ERR_INVALID);
  }

  // 3) Concurrent sub/pub counters, untracked flags, and status on non-zero instance == 2.
  const orb_metadata &packed_meta = packed_topics[idx];
  orb_pub_t p0 = ORB_PUB_INITIALIZER;
  orb_pub_t p1 = ORB_PUB_INITIALIZER;
  orb_pub_t p2 = ORB_PUB_INITIALIZER;
  unsigned out_inst = 99u;
  ASSERT_EQ(orb_pub_create_multi(&p0, &packed_meta, &out_inst), ORB_OK);
  ASSERT_EQ(out_inst, 0u);
  ASSERT_EQ(orb_pub_create_multi(&p1, &packed_meta, &out_inst), ORB_OK);
  ASSERT_EQ(out_inst, 1u);
  ASSERT_EQ(orb_pub_create_multi(&p2, &packed_meta, &out_inst), ORB_OK);
  ASSERT_EQ(out_inst, 2u);

  auto *node2 = uorb::DeviceMaster::get_instance().GetDeviceNode(packed_meta, 2u);
  ASSERT_NE(node2, nullptr);
  ASSERT_EQ(node2->instance(), 2u);
  orb_pub_destroy(&p0);
  orb_pub_destroy(&p1);

  orb_test_s init_v{};
  init_v.val = 123;
  ASSERT_EQ(orb_pub_publish(p2, &init_v), ORB_OK);
  ASSERT_EQ(orb_pub_publish_once(&packed_meta, &init_v), ORB_OK);

  constexpr int kChurnThreads = 4;
  constexpr int kStatusThreads = 2;
  constexpr int kIters = 250;
  std::atomic<int> ready{0};
  std::atomic<bool> go{false};
  std::atomic<bool> churn_done{false};

  std::vector<std::thread> threads;
  threads.reserve(kChurnThreads + kStatusThreads);

  for (int t = 0; t < kChurnThreads; ++t) {
    threads.emplace_back([&]() {
      ready.fetch_add(1, std::memory_order_acq_rel);
      while (!go.load(std::memory_order_acquire)) {
        std::this_thread::yield();
      }
      for (int i = 0; i < kIters; ++i) {
        orb_sub_t s2 = ORB_SUB_INITIALIZER;
        ASSERT_EQ(orb_sub_create_multi(&s2, &packed_meta, 2u), ORB_OK);
        node2->add_publisher();
        orb_test_s tmp{};
        ASSERT_EQ(orb_sub_copy(s2, &tmp), ORB_OK);
        ASSERT_GE(tmp.val, 123);
        node2->remove_publisher();
        orb_sub_destroy(&s2);
      }
    });
  }

  for (int t = 0; t < kStatusThreads; ++t) {
    threads.emplace_back([&, t]() {
      ready.fetch_add(1, std::memory_order_acq_rel);
      while (!go.load(std::memory_order_acquire)) {
        std::this_thread::yield();
      }
      orb_test_s pm{};
      pm.val = 200 + t;
      for (int iter = 0; !churn_done.load(std::memory_order_acquire) || iter < 5; ++iter) {
        node2->mark_untracked_subscriber();
        node2->mark_untracked_publisher();
        const orb_err perr = orb_pub_publish_once(&packed_meta, &pm);
        ASSERT_TRUE(perr == ORB_OK || perr == ORB_ERR_BUSY);
        orb_test_s cm{};
        ASSERT_EQ(orb_sub_copy_once(&packed_meta, &cm), ORB_OK);
        orb_status st{};
        ASSERT_EQ(orb_get_topic_status(&packed_meta, 2u, &st), ORB_OK);
        ASSERT_EQ(node2->instance(), 2u);
        ASSERT_LE(st.subscriber_count, 0x7Fu);
        ASSERT_LE(st.publisher_count, 0x7Fu);
      }
    });
  }

  while (ready.load(std::memory_order_acquire) < kChurnThreads + kStatusThreads) {
    std::this_thread::yield();
  }
  go.store(true, std::memory_order_release);

  for (int i = 0; i < kChurnThreads; ++i) {
    threads[i].join();
  }
  churn_done.store(true, std::memory_order_release);
  for (int i = kChurnThreads; i < kChurnThreads + kStatusThreads; ++i) {
    threads[i].join();
  }

  orb_status st2{};
  ASSERT_EQ(orb_get_topic_status(&packed_meta, 2u, &st2), ORB_OK);
  ASSERT_EQ(node2->instance(), 2u);
  ASSERT_EQ(st2.subscriber_count, 0u);
  ASSERT_EQ(st2.publisher_count, 1u);
  ASSERT_TRUE(st2.has_untracked_subscriber);
  ASSERT_TRUE(st2.has_untracked_publisher);

  orb_status st0{};
  ASSERT_EQ(orb_get_topic_status(&packed_meta, 0u, &st0), ORB_OK);
  ASSERT_EQ(st0.subscriber_count, 0u);
  ASSERT_EQ(st0.publisher_count, 0u);
  ASSERT_TRUE(st0.has_untracked_subscriber);
  ASSERT_TRUE(st0.has_untracked_publisher);

  struct Inst2Visit {
    const orb_metadata *target;
    bool found_inst2{false};
  } visit{&packed_meta, false};
  orb_for_each_topic(
      [](const orb_metadata *m, unsigned int inst, const orb_status *, void *ctx) -> bool {
        auto *v = static_cast<Inst2Visit *>(ctx);
        if (m == v->target && inst == 2u) {
          v->found_inst2 = true;
          return false;
        }
        return true;
      },
      &visit);
  ASSERT_TRUE(visit.found_inst2);

  orb_pub_destroy(&p2);
  ASSERT_EQ(orb_get_topic_status(&packed_meta, 2u, &st2), ORB_OK);
  ASSERT_EQ(node2->instance(), 2u);
  ASSERT_EQ(st2.subscriber_count, 0u);
  ASSERT_EQ(st2.publisher_count, 0u);
  ASSERT_TRUE(st2.has_untracked_subscriber);
  ASSERT_TRUE(st2.has_untracked_publisher);
}

namespace {

orb_instance_slot_t g_pre_main_instances[1]{};
const struct orb_metadata g_pre_main_topic = {
    "orb_pre_main_siof_test",
    "",
    g_pre_main_instances,
    uorb::topic_hash("orb_pre_main_siof_test"),
    sizeof(orb_test_s),
    0,
    1,
    ORB_DURABILITY_DURABLE,
    1,
};

struct PreMainSiofProbe {
  orb_err prealloc_err{ORB_ERR_INVALID};
  orb_err pub_err{ORB_ERR_INVALID};
  orb_err publish_err{ORB_ERR_INVALID};
  orb_err sub_err{ORB_ERR_INVALID};
  orb_err copy_err{ORB_ERR_INVALID};
  int copied_val{0};
  bool found_in_pre_main_enum{false};

  PreMainSiofProbe() {
    prealloc_err = orb_topic_preallocate(&g_pre_main_topic, 0u);
    orb_pub_t pub = ORB_PUB_INITIALIZER;
    pub_err = orb_pub_create(&pub, &g_pre_main_topic);
    if (pub_err == ORB_OK) {
      orb_test_s msg{};
      msg.val = 4242;
      publish_err = orb_pub_publish(pub, &msg);
    }
    orb_sub_t sub = ORB_SUB_INITIALIZER;
    sub_err = orb_sub_create(&sub, &g_pre_main_topic);
    if (sub_err == ORB_OK) {
      orb_test_s out{};
      copy_err = orb_sub_copy(sub, &out);
      copied_val = out.val;
    }
    orb_for_each_topic(
        [](const orb_metadata *m, unsigned int inst, const orb_status *, void *ctx) -> bool {
          if (m == &g_pre_main_topic && inst == 0u) {
            *static_cast<bool *>(ctx) = true;
            return false;
          }
          return true;
        },
        &found_in_pre_main_enum);
    orb_sub_destroy(&sub);
    orb_pub_destroy(&pub);
  }
};

const PreMainSiofProbe g_pre_main_probe;

}  // namespace

TEST_F(UnitTest, pre_main_static_init_order_safe) {
  ASSERT_EQ(g_pre_main_probe.prealloc_err, ORB_OK);
  ASSERT_EQ(g_pre_main_probe.pub_err, ORB_OK);
  ASSERT_EQ(g_pre_main_probe.publish_err, ORB_OK);
  ASSERT_EQ(g_pre_main_probe.sub_err, ORB_OK);
  ASSERT_EQ(g_pre_main_probe.copy_err, ORB_OK);
  ASSERT_EQ(g_pre_main_probe.copied_val, 4242);
  ASSERT_TRUE(g_pre_main_probe.found_in_pre_main_enum);

  // After all .init_array constructors have finished, the pre-main DeviceNode
  // must still be registered in DeviceMaster::node_list_ and readable.
  bool found_after_main = false;
  orb_for_each_topic(
      [](const orb_metadata *m, unsigned int inst, const orb_status *, void *ctx) -> bool {
        if (m == &g_pre_main_topic && inst == 0u) {
          *static_cast<bool *>(ctx) = true;
          return false;
        }
        return true;
      },
      &found_after_main);
  ASSERT_TRUE(found_after_main);

  orb_test_s out{};
  ASSERT_EQ(orb_sub_copy_once(&g_pre_main_topic, &out), ORB_OK);
  ASSERT_EQ(out.val, 4242);
}

}  // namespace uORBTest
