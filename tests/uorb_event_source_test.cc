/****************************************************************************
 *
 * uORB + uevent EventSource integration tests.
 *
 ****************************************************************************/

#include <gtest/gtest.h>
#include <uevent/uevent.h>
#include <uorb/topics/orb_test.h>
#include <uorb/topics/orb_test_medium.h>
#include <uorb/uorb.h>

#include <atomic>
#include <chrono>
#include <cstdlib>
#include <thread>
#include <vector>

// ---- orb_sub_event_source ----

TEST(UorbEventSourceTest, EventSourceFromSubscriber) {
  orb_sub_t sub = ORB_SUB_INITIALIZER;
  EXPECT_EQ(orb_sub_create(&sub, ORB_ID(orb_test)), ORB_OK);
  ASSERT_NE(sub._handle, nullptr);

  uevent_source_t src = orb_sub_event_source(sub);
  ASSERT_NE(src._handle, nullptr);

  // Calling uevent_source_destroy() on a borrowed subscriber source must be a
  // safe no-op (resets handle without deleting ReceiverLocal).
  uevent_source_destroy(&src);
  EXPECT_EQ(src._handle, nullptr);

  // Subscriber must remain valid and usable afterwards.
  uevent_source_t src2 = orb_sub_event_source(sub);
  EXPECT_NE(src2._handle, nullptr);

  orb_sub_destroy(&sub);
}

TEST(UorbEventSourceTest, EventSourceFromNullSubscriberReturnsEmpty) {
  orb_sub_t empty_sub = ORB_SUB_INITIALIZER;
  uevent_source_t src = orb_sub_event_source(empty_sub);
  EXPECT_EQ(src._handle, nullptr);
}

// ---- Source lifecycle with uevent_add/remove ----

TEST(UorbEventSourceTest, SourceAddRemoveLoop) {
  orb_sub_t sub = ORB_SUB_INITIALIZER;
  EXPECT_EQ(orb_sub_create(&sub, ORB_ID(orb_test)), ORB_OK);
  ASSERT_NE(sub._handle, nullptr);

  uevent_source_t src = orb_sub_event_source(sub);
  ASSERT_NE(src._handle, nullptr);

  uevent_t base = UEVENT_INITIALIZER;
  ASSERT_EQ(uevent_create(&base), 0);
  ASSERT_NE(base._handle, nullptr);

  // Add, loop (no data), remove — should work repeatedly
  for (int i = 0; i < 5; ++i) {
    ASSERT_EQ(uevent_add(&base, &src, 0), 0);
    uevent_source_t ready[1] = {UEVENT_SOURCE_INITIALIZER};
    uevent_loop(&base, ready, 1, 0);
    ASSERT_EQ(uevent_remove(&base, &src), 0);
  }

  uevent_destroy(&base);
  orb_sub_destroy(&sub);
}

// ---- Publish triggers source ready ----

TEST(UorbEventSourceTest, PublishTriggersReady) {
  orb_pub_t pub = ORB_PUB_INITIALIZER;
  EXPECT_EQ(orb_pub_create(&pub, ORB_ID(orb_test)), ORB_OK);
  ASSERT_NE(pub._handle, nullptr);

  orb_sub_t sub = ORB_SUB_INITIALIZER;
  EXPECT_EQ(orb_sub_create(&sub, ORB_ID(orb_test)), ORB_OK);
  ASSERT_NE(sub._handle, nullptr);

  // Drain initial data
  orb_test_s drain{};
  for (int i = 0; i < 8 && orb_sub_check_update(sub); ++i) {
    orb_sub_copy(sub, &drain);
  }

  uevent_source_t src = orb_sub_event_source(sub);
  ASSERT_NE(src._handle, nullptr);

  uevent_t base = UEVENT_INITIALIZER;
  ASSERT_EQ(uevent_create(&base), 0);
  ASSERT_NE(base._handle, nullptr);
  ASSERT_EQ(uevent_add(&base, &src, 0), 0);

  // No data initially
  uevent_source_t ready[1] = {UEVENT_SOURCE_INITIALIZER};
  EXPECT_EQ(uevent_loop(&base, ready, 1, 0), 0);

  // Publish
  orb_test_s msg{};
  msg.val = 42;
  ASSERT_EQ(orb_pub_publish(pub, &msg), ORB_OK);

  // Loop should return the source
  ASSERT_EQ(uevent_loop(&base, ready, 1, 100), 1);
  EXPECT_EQ(ready[0]._handle, src._handle);

  // Copy data
  ASSERT_EQ(orb_sub_copy(sub, &msg), ORB_OK);
  EXPECT_EQ(msg.val, 42);

  // No more data
  EXPECT_EQ(uevent_loop(&base, ready, 1, 0), 0);

  ASSERT_EQ(uevent_remove(&base, &src), 0);
  uevent_destroy(&base);
  orb_sub_destroy(&sub);
  orb_pub_destroy(&pub);
}

// ---- Publish from another thread wakes blocking loop ----

TEST(UorbEventSourceTest, PublishFromThreadWakesBlockingLoop) {
  orb_pub_t pub = ORB_PUB_INITIALIZER;
  EXPECT_EQ(orb_pub_create(&pub, ORB_ID(orb_test)), ORB_OK);
  ASSERT_NE(pub._handle, nullptr);

  orb_sub_t sub = ORB_SUB_INITIALIZER;
  EXPECT_EQ(orb_sub_create(&sub, ORB_ID(orb_test)), ORB_OK);
  ASSERT_NE(sub._handle, nullptr);

  // Drain initial data
  orb_test_s drain{};
  for (int i = 0; i < 8 && orb_sub_check_update(sub); ++i) {
    orb_sub_copy(sub, &drain);
  }

  uevent_source_t src = orb_sub_event_source(sub);
  ASSERT_NE(src._handle, nullptr);

  uevent_t base = UEVENT_INITIALIZER;
  ASSERT_EQ(uevent_create(&base), 0);
  ASSERT_NE(base._handle, nullptr);
  ASSERT_EQ(uevent_add(&base, &src, 0), 0);

  std::thread publisher([&]() {
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    orb_test_s msg{};
    msg.val = 99;
    orb_pub_publish(pub, &msg);
  });

  uevent_source_t ready[1] = {UEVENT_SOURCE_INITIALIZER};
  auto t0 = std::chrono::steady_clock::now();
  ASSERT_EQ(uevent_loop(&base, ready, 1, -1), 1);
  auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
                     std::chrono::steady_clock::now() - t0)
                     .count();
  EXPECT_GE(elapsed, 25);
  EXPECT_EQ(ready[0]._handle, src._handle);

  publisher.join();

  ASSERT_EQ(uevent_remove(&base, &src), 0);
  uevent_destroy(&base);
  orb_sub_destroy(&sub);
  orb_pub_destroy(&pub);
}

// ---- Multiple topics with separate sources ----

TEST(UorbEventSourceTest, MultipleTopicsMultipleSources) {
  orb_pub_t pub1 = ORB_PUB_INITIALIZER;
  orb_pub_t pub2 = ORB_PUB_INITIALIZER;
  EXPECT_EQ(orb_pub_create(&pub1, ORB_ID(orb_test)), ORB_OK);
  EXPECT_EQ(orb_pub_create(&pub2, ORB_ID(orb_test_medium)), ORB_OK);
  ASSERT_NE(pub1._handle, nullptr);
  ASSERT_NE(pub2._handle, nullptr);

  orb_sub_t sub1 = ORB_SUB_INITIALIZER;
  orb_sub_t sub2 = ORB_SUB_INITIALIZER;
  EXPECT_EQ(orb_sub_create(&sub1, ORB_ID(orb_test)), ORB_OK);
  EXPECT_EQ(orb_sub_create(&sub2, ORB_ID(orb_test_medium)), ORB_OK);
  ASSERT_NE(sub1._handle, nullptr);
  ASSERT_NE(sub2._handle, nullptr);

  // Drain initial data
  orb_test_s drain1{};
  orb_test_medium_s drain2{};
  for (int i = 0; i < 8 && orb_sub_check_update(sub1); ++i) orb_sub_copy(sub1, &drain1);
  for (int i = 0; i < 8 && orb_sub_check_update(sub2); ++i) orb_sub_copy(sub2, &drain2);

  uevent_source_t src1 = orb_sub_event_source(sub1);
  uevent_source_t src2 = orb_sub_event_source(sub2);
  ASSERT_NE(src1._handle, nullptr);
  ASSERT_NE(src2._handle, nullptr);

  uevent_t base = UEVENT_INITIALIZER;
  ASSERT_EQ(uevent_create(&base), 0);
  ASSERT_NE(base._handle, nullptr);
  ASSERT_EQ(uevent_add(&base, &src1, 0), 0);
  ASSERT_EQ(uevent_add(&base, &src2, 0), 0);

  // Publish to topic 1 only
  orb_test_s msg1{};
  msg1.val = 111;
  orb_pub_publish(pub1, &msg1);

  uevent_source_t ready[2] = {UEVENT_SOURCE_INITIALIZER};
  int n = uevent_loop(&base, ready, 2, 100);
  ASSERT_EQ(n, 1);
  EXPECT_EQ(ready[0]._handle, src1._handle);
  // Copy to clear readiness
  orb_test_s recv1{};
  orb_sub_copy(sub1, &recv1);

  // Publish to topic 2 only
  orb_test_medium_s msg2{};
  msg2.val = 222;
  orb_pub_publish(pub2, &msg2);

  n = uevent_loop(&base, ready, 2, 100);
  ASSERT_EQ(n, 1);
  EXPECT_EQ(ready[0]._handle, src2._handle);
  // Copy to clear readiness
  orb_test_medium_s recv2{};
  orb_sub_copy(sub2, &recv2);

  // Publish to both
  msg1.val = 333;
  orb_pub_publish(pub1, &msg1);
  msg2.val = 444;
  orb_pub_publish(pub2, &msg2);

  n = uevent_loop(&base, ready, 2, 100);
  ASSERT_EQ(n, 2);

  ASSERT_EQ(uevent_remove(&base, &src1), 0);
  ASSERT_EQ(uevent_remove(&base, &src2), 0);
  uevent_destroy(&base);
  orb_sub_destroy(&sub1);
  orb_sub_destroy(&sub2);
  orb_pub_destroy(&pub1);
  orb_pub_destroy(&pub2);
}

// ---- Full lifecycle: add, publish, copy, remove across cycles ----

TEST(UorbEventSourceTest, FullLifecycleMultipleCycles) {
  orb_pub_t pub = ORB_PUB_INITIALIZER;
  EXPECT_EQ(orb_pub_create(&pub, ORB_ID(orb_test)), ORB_OK);
  ASSERT_NE(pub._handle, nullptr);

  orb_sub_t sub = ORB_SUB_INITIALIZER;
  EXPECT_EQ(orb_sub_create(&sub, ORB_ID(orb_test)), ORB_OK);
  ASSERT_NE(sub._handle, nullptr);

  // Drain initial data
  orb_test_s drain{};
  for (int i = 0; i < 8 && orb_sub_check_update(sub); ++i) orb_sub_copy(sub, &drain);

  uevent_t base = UEVENT_INITIALIZER;
  ASSERT_EQ(uevent_create(&base), 0);
  ASSERT_NE(base._handle, nullptr);

  for (int cycle = 0; cycle < 10; ++cycle) {
    uevent_source_t src = orb_sub_event_source(sub);
    ASSERT_NE(src._handle, nullptr);
    ASSERT_EQ(uevent_add(&base, &src, 0), 0);

    orb_test_s msg{};
    msg.val = cycle * 10;
    ASSERT_EQ(orb_pub_publish(pub, &msg), ORB_OK);

    uevent_source_t ready[1] = {UEVENT_SOURCE_INITIALIZER};
    ASSERT_EQ(uevent_loop(&base, ready, 1, 100), 1);
    EXPECT_EQ(ready[0]._handle, src._handle);

    ASSERT_EQ(orb_sub_copy(sub, &msg), ORB_OK);
    EXPECT_EQ(msg.val, cycle * 10);

    ASSERT_EQ(uevent_remove(&base, &src), 0);
  }

  uevent_destroy(&base);
  orb_sub_destroy(&sub);
  orb_pub_destroy(&pub);
}

// ---- Multi-instance publisher + subscriber ----

TEST(UorbEventSourceTest, MultiInstanceEventSource) {
  unsigned instance0 = 0;
  unsigned instance1 = 0;
  orb_pub_t pub0 = ORB_PUB_INITIALIZER;
  orb_pub_t pub1 = ORB_PUB_INITIALIZER;
  ASSERT_EQ(orb_pub_create_multi(&pub0, ORB_ID(orb_test), &instance0), ORB_OK);
  ASSERT_NE(pub0._handle, nullptr);
  ASSERT_EQ(instance0, 0u);

  ASSERT_EQ(orb_pub_create_multi(&pub1, ORB_ID(orb_test), &instance1), ORB_OK);
  ASSERT_NE(pub1._handle, nullptr);
  ASSERT_EQ(instance1, 1u);

  orb_sub_t sub_multi = ORB_SUB_INITIALIZER;
  ASSERT_EQ(orb_sub_create_multi(&sub_multi, ORB_ID(orb_test), 1), ORB_OK);
  ASSERT_NE(sub_multi._handle, nullptr);

  orb_test_s drain{};
  for (int i = 0; i < 8 && orb_sub_check_update(sub_multi); ++i) {
    orb_sub_copy(sub_multi, &drain);
  }

  uevent_source_t src = orb_sub_event_source(sub_multi);
  ASSERT_NE(src._handle, nullptr);

  uevent_t base = UEVENT_INITIALIZER;
  ASSERT_EQ(uevent_create(&base), 0);
  ASSERT_NE(base._handle, nullptr);
  ASSERT_EQ(uevent_add(&base, &src, 0), 0);

  orb_test_s msg{};
  msg.val = 777;
  ASSERT_EQ(orb_pub_publish(pub1, &msg), ORB_OK);

  uevent_source_t ready[1] = {UEVENT_SOURCE_INITIALIZER};
  ASSERT_EQ(uevent_loop(&base, ready, 1, 100), 1);
  EXPECT_EQ(ready[0]._handle, src._handle);

  orb_test_s recv{};
  ASSERT_EQ(orb_sub_copy(sub_multi, &recv), ORB_OK);
  EXPECT_EQ(recv.val, 777);

  msg.val = 888;
  ASSERT_EQ(orb_pub_publish(pub0, &msg), ORB_OK);
  EXPECT_EQ(uevent_loop(&base, ready, 1, 0), 0);

  ASSERT_EQ(uevent_remove(&base, &src), 0);
  uevent_destroy(&base);
  orb_sub_destroy(&sub_multi);
  orb_pub_destroy(&pub1);
  orb_pub_destroy(&pub0);
}

// ---- Burst publish coalescing: 1000 messages, one event ----

TEST(UorbEventSourceTest, BurstPublishCoalescing) {
  orb_pub_t pub = ORB_PUB_INITIALIZER;
  EXPECT_EQ(orb_pub_create(&pub, ORB_ID(orb_test)), ORB_OK);
  ASSERT_NE(pub._handle, nullptr);

  orb_sub_t sub = ORB_SUB_INITIALIZER;
  EXPECT_EQ(orb_sub_create(&sub, ORB_ID(orb_test)), ORB_OK);
  ASSERT_NE(sub._handle, nullptr);

  orb_test_s drain{};
  for (int i = 0; i < 8 && orb_sub_check_update(sub); ++i) {
    orb_sub_copy(sub, &drain);
  }

  uevent_source_t src = orb_sub_event_source(sub);
  ASSERT_NE(src._handle, nullptr);

  uevent_t base = UEVENT_INITIALIZER;
  ASSERT_EQ(uevent_create(&base), 0);
  ASSERT_NE(base._handle, nullptr);
  ASSERT_EQ(uevent_add(&base, &src, 0), 0);

  const int burst_count = 1000;
  const int last_val = burst_count - 1;
  orb_test_s msg{};
  for (int i = 0; i < burst_count; ++i) {
    msg.val = i;
    ASSERT_EQ(orb_pub_publish(pub, &msg), ORB_OK);
  }

  uevent_source_t ready[1] = {UEVENT_SOURCE_INITIALIZER};
  int n = uevent_loop(&base, ready, 1, 0);
  EXPECT_GE(n, 1);

  orb_test_s recv{};
  ASSERT_EQ(orb_sub_copy(sub, &recv), ORB_OK);
  EXPECT_EQ(recv.val, last_val);

  ASSERT_EQ(uevent_remove(&base, &src), 0);
  uevent_destroy(&base);
  orb_sub_destroy(&sub);
  orb_pub_destroy(&pub);
}

// ---- Fan-out: one publication, 50 subscribers ----

TEST(UorbEventSourceTest, FanOutManySubscribers) {
  constexpr int kN = 50;

  orb_pub_t pub = ORB_PUB_INITIALIZER;
  EXPECT_EQ(orb_pub_create(&pub, ORB_ID(orb_test)), ORB_OK);
  ASSERT_NE(pub._handle, nullptr);

  orb_sub_t subs[kN];
  for (int i = 0; i < kN; ++i) {
    subs[i] = ORB_SUB_INITIALIZER;
    ASSERT_EQ(orb_sub_create(&subs[i], ORB_ID(orb_test)), ORB_OK);
    ASSERT_NE(subs[i]._handle, nullptr);
  }

  orb_test_s drain{};
  for (int i = 0; i < kN; ++i) {
    for (int j = 0; j < 8 && orb_sub_check_update(subs[i]); ++j) {
      orb_sub_copy(subs[i], &drain);
    }
  }

  uevent_source_t srcs[kN];
  for (int i = 0; i < kN; ++i) {
    srcs[i] = orb_sub_event_source(subs[i]);
    ASSERT_NE(srcs[i]._handle, nullptr);
  }

  uevent_t base = UEVENT_INITIALIZER;
  ASSERT_EQ(uevent_create(&base), 0);
  ASSERT_NE(base._handle, nullptr);
  for (int i = 0; i < kN; ++i) {
    ASSERT_EQ(uevent_add(&base, &srcs[i], 0), 0);
  }

  orb_test_s msg{};
  msg.val = 12345;
  ASSERT_EQ(orb_pub_publish(pub, &msg), ORB_OK);

  uevent_source_t ready[kN];
  for (int i = 0; i < kN; ++i) ready[i] = UEVENT_SOURCE_INITIALIZER;
  int n = uevent_loop(&base, ready, kN, 100);
  ASSERT_EQ(n, kN);

  for (int i = 0; i < kN; ++i) {
    bool matched = false;
    for (int j = 0; j < kN; ++j) {
      if (ready[i]._handle == srcs[j]._handle) {
        orb_test_s recv{};
        ASSERT_EQ(orb_sub_copy(subs[j], &recv), ORB_OK);
        EXPECT_EQ(recv.val, 12345);
        matched = true;
        break;
      }
    }
    EXPECT_TRUE(matched);
  }

  for (int i = 0; i < kN; ++i) {
    ASSERT_EQ(uevent_remove(&base, &srcs[i]), 0);
  }
  uevent_destroy(&base);
  for (int i = 0; i < kN; ++i) {
    orb_sub_destroy(&subs[i]);
  }
  orb_pub_destroy(&pub);
}

TEST(UorbEventSourceTest, EdgeArmedSpuriousWakeupNoStarvation) {
  static orb_instance_slot_t topic_a_instances[ORB_MULTI_MAX_INSTANCES]{};
  static orb_instance_slot_t topic_b_instances[ORB_MULTI_MAX_INSTANCES]{};
  static const struct orb_metadata topic_a = {
      "orb_edge_rearm_a", "", topic_a_instances, uorb::topic_hash("orb_edge_rearm_a"),
      sizeof(orb_test_s), 0, 1, ORB_DURABILITY_VOLATILE, ORB_MULTI_MAX_INSTANCES};
  static const struct orb_metadata topic_b = {
      "orb_edge_rearm_b", "", topic_b_instances, uorb::topic_hash("orb_edge_rearm_b"),
      sizeof(orb_test_s), 0, 1, ORB_DURABILITY_VOLATILE, ORB_MULTI_MAX_INSTANCES};

  orb_pub_t pub_a = ORB_PUB_INITIALIZER;
  orb_pub_t pub_b = ORB_PUB_INITIALIZER;
  orb_sub_t sub_a = ORB_SUB_INITIALIZER;
  orb_sub_t sub_b = ORB_SUB_INITIALIZER;
  ASSERT_EQ(orb_pub_create(&pub_a, &topic_a), ORB_OK);
  ASSERT_EQ(orb_pub_create(&pub_b, &topic_b), ORB_OK);
  ASSERT_EQ(orb_sub_create(&sub_a, &topic_a), ORB_OK);
  ASSERT_EQ(orb_sub_create(&sub_b, &topic_b), ORB_OK);

  uevent_t base = UEVENT_INITIALIZER;
  ASSERT_EQ(uevent_create(&base), UEVENT_OK);
  uevent_source_t src_a = orb_sub_event_source(sub_a);
  uevent_source_t src_b = orb_sub_event_source(sub_b);
  src_a.data.u32 = 1u;
  src_b.data.u32 = 2u;
  ASSERT_EQ(uevent_add(&base, &src_a, 0), UEVENT_OK);
  ASSERT_EQ(uevent_add(&base, &src_b, 0), UEVENT_OK);

  // Trigger topic B -> puts src_b into ready_queue_ and disarms its edge.
  orb_test_s msg_b{};
  msg_b.val = 10;
  ASSERT_EQ(orb_pub_publish(pub_b, &msg_b), ORB_OK);

  // Consume B directly BEFORE uevent_loop() drains ready_queue_ so src_b sees a
  // spurious non-ready dequeue while topic A continuously arrives.
  orb_test_s pre_drain{};
  ASSERT_EQ(orb_sub_copy(sub_b, &pre_drain), ORB_OK);
  ASSERT_EQ(pre_drain.val, 10);

  std::atomic<bool> stop_a{false};
  std::thread flood_a([&]() {
    orb_test_s ma{};
    while (!stop_a.load(std::memory_order_acquire)) {
      ++ma.val;
      ASSERT_EQ(orb_pub_publish(pub_a, &ma), ORB_OK);
    }
  });

  // Pump one iteration so src_b experiences DequeueReadyLocked with !is_ready().
  uevent_source_t ready[2] = {UEVENT_SOURCE_INITIALIZER, UEVENT_SOURCE_INITIALIZER};
  int n = uevent_loop(&base, ready, 2, 100);
  ASSERT_GE(n, 0);
  for (int i = 0; i < n; ++i) {
    if (ready[i].data.u32 == 1u) {
      orb_test_s tmp{};
      (void)orb_sub_copy(sub_a, &tmp);
    }
  }

  // Publish new data on topic B: src_b must have been re-armed and not starved by topic A.
  msg_b.val = 20;
  ASSERT_EQ(orb_pub_publish(pub_b, &msg_b), ORB_OK);

  bool got_b = false;
  for (int iter = 0; iter < 50 && !got_b; ++iter) {
    for (int i = 0; i < 2; ++i) ready[i] = UEVENT_SOURCE_INITIALIZER;
    n = uevent_loop(&base, ready, 2, 100);
    ASSERT_GT(n, 0);
    for (int i = 0; i < n; ++i) {
      if (ready[i].data.u32 == 1u) {
        orb_test_s tmp{};
        (void)orb_sub_copy(sub_a, &tmp);
      } else if (ready[i].data.u32 == 2u) {
        orb_test_s rb{};
        ASSERT_EQ(orb_sub_copy(sub_b, &rb), ORB_OK);
        ASSERT_EQ(rb.val, 20);
        got_b = true;
      }
    }
  }

  stop_a.store(true, std::memory_order_release);
  flood_a.join();
  ASSERT_TRUE(got_b);

  ASSERT_EQ(uevent_remove(&base, &src_a), UEVENT_OK);
  ASSERT_EQ(uevent_remove(&base, &src_b), UEVENT_OK);
  uevent_destroy(&base);
  orb_sub_destroy(&sub_a);
  orb_sub_destroy(&sub_b);
  orb_pub_destroy(&pub_a);
  orb_pub_destroy(&pub_b);
}

TEST(UorbEventSourceTest, HighRateBurstPublishWithSlowWaiterStress) {
  static orb_instance_slot_t burst_instances[2][ORB_MULTI_MAX_INSTANCES]{};
  static const struct orb_metadata burst_topics[] = {
      {"orb_burst_state_pp", "", burst_instances[0], uorb::topic_hash("orb_burst_state_pp"),
       sizeof(orb_test_s), 0, 1, ORB_DURABILITY_VOLATILE, ORB_MULTI_MAX_INSTANCES},
      {"orb_burst_nonpow2_q5", "", burst_instances[1], uorb::topic_hash("orb_burst_nonpow2_q5"),
       sizeof(orb_test_s), 0, 5, ORB_DURABILITY_VOLATILE, ORB_MULTI_MAX_INSTANCES},
  };

  for (const auto &meta : burst_topics) {
    orb_pub_t pub = ORB_PUB_INITIALIZER;
    orb_sub_t sub = ORB_SUB_INITIALIZER;
    ASSERT_EQ(orb_pub_create(&pub, &meta), ORB_OK);
    ASSERT_EQ(orb_sub_create(&sub, &meta), ORB_OK);

    uevent_t base = UEVENT_INITIALIZER;
    ASSERT_EQ(uevent_create(&base), UEVENT_OK);
    uevent_source_t src = orb_sub_event_source(sub);
    ASSERT_EQ(uevent_add(&base, &src, 0), UEVENT_OK);

    constexpr int kTotalMsgs = 5000;
    std::atomic<bool> start_burst{false};
    std::thread publisher([&]() {
      while (!start_burst.load(std::memory_order_acquire)) {
        std::this_thread::yield();
      }
      orb_test_s msg{};
      for (int i = 1; i <= kTotalMsgs; ++i) {
        msg.val = i;
        ASSERT_EQ(orb_pub_publish(pub, &msg), ORB_OK);
      }
    });

    start_burst.store(true, std::memory_order_release);

    int last_val = 0;
    while (last_val < kTotalMsgs) {
      uevent_source_t ready[1] = {UEVENT_SOURCE_INITIALIZER};
      const int n = uevent_loop(&base, ready, 1, 2000);
      ASSERT_EQ(n, 1);
      orb_test_s recv{};
      while (orb_sub_check_update(sub)) {
        ASSERT_EQ(orb_sub_copy(sub, &recv), ORB_OK);
        ASSERT_GT(recv.val, last_val);
        last_val = recv.val;
      }
    }

    publisher.join();
    ASSERT_EQ(last_val, kTotalMsgs);
    ASSERT_FALSE(orb_sub_check_update(sub));

    ASSERT_EQ(uevent_remove(&base, &src), UEVENT_OK);
    uevent_destroy(&base);
    orb_sub_destroy(&sub);
    orb_pub_destroy(&pub);
  }
}

TEST(UorbEventSourceTest, LazyAllocationIdempotentOomAndConcurrentGet) {
  struct RestoreGuard {
    ~RestoreGuard() { (void)orb_set_allocator(nullptr, nullptr); }
  } restore_guard;

  ASSERT_EQ(orb_topic_preallocate(ORB_ID(orb_test), 0u), ORB_OK);

  static std::atomic<int> alloc_calls{0};
  static std::atomic<int> free_calls{0};
  static std::atomic<size_t> last_alloc_size{0};
  static std::atomic<bool> fail_next{false};
  alloc_calls.store(0);
  free_calls.store(0);
  last_alloc_size.store(0);
  fail_next.store(false);

  ASSERT_EQ(orb_set_allocator(
                [](size_t n) -> void * {
                  if (fail_next.exchange(false, std::memory_order_acq_rel)) {
                    return nullptr;
                  }
                  last_alloc_size.store(n, std::memory_order_release);
                  alloc_calls.fetch_add(1, std::memory_order_relaxed);
                  return std::malloc(n);
                },
                [](void *p) {
                  free_calls.fetch_add(1, std::memory_order_relaxed);
                  std::free(p);
                }),
            ORB_OK);

  // 1) Pure polling subscriber: only 1 compact allocation (<= 24 B) and 0 extra on copy/check.
  orb_pub_t pub = ORB_PUB_INITIALIZER;
  ASSERT_EQ(orb_pub_create(&pub, ORB_ID(orb_test)), ORB_OK);
  orb_sub_t sub = ORB_SUB_INITIALIZER;
  ASSERT_EQ(orb_sub_create(&sub, ORB_ID(orb_test)), ORB_OK);
  ASSERT_EQ(alloc_calls.load(), 1);
  ASSERT_LE(last_alloc_size.load(), 24u);

  orb_test_s msg{};
  msg.val = 101;
  ASSERT_EQ(orb_pub_publish(pub, &msg), ORB_OK);
  ASSERT_TRUE(orb_sub_check_update(sub));
  orb_test_s got{};
  ASSERT_EQ(orb_sub_copy(sub, &got), ORB_OK);
  ASSERT_EQ(got.val, 101);
  ASSERT_EQ(alloc_calls.load(), 1);
  ASSERT_EQ(free_calls.load(), 0);

  // 2) Fault injection on lazy orb_sub_event_source(): returns empty handle cleanly, polling works.
  fail_next.store(true, std::memory_order_release);
  uevent_source_t oom_src = orb_sub_event_source(sub);
  ASSERT_EQ(oom_src._handle, nullptr);
  ASSERT_EQ(alloc_calls.load(), 1);

  msg.val = 202;
  ASSERT_EQ(orb_pub_publish(pub, &msg), ORB_OK);
  ASSERT_TRUE(orb_sub_check_update(sub));
  ASSERT_EQ(orb_sub_copy(sub, &got), ORB_OK);
  ASSERT_EQ(got.val, 202);

  // 3) Successful lazy creation, idempotency, borrowed uevent_source_destroy() no-op, and teardown.
  uevent_source_t src1 = orb_sub_event_source(sub);
  ASSERT_NE(src1._handle, nullptr);
  ASSERT_EQ(alloc_calls.load(), 2);

  uevent_source_t src2 = orb_sub_event_source(sub);
  ASSERT_EQ(src2._handle, src1._handle);
  ASSERT_EQ(alloc_calls.load(), 2);

  uevent_source_destroy(&src1);
  ASSERT_EQ(src1._handle, nullptr);
  ASSERT_EQ(free_calls.load(), 0);

  uevent_source_t src3 = orb_sub_event_source(sub);
  ASSERT_EQ(src3._handle, src2._handle);

  orb_sub_destroy(&sub);
  ASSERT_EQ(free_calls.load(), 2);

  // 4) Concurrent orb_sub_event_source() CAS race across 4 threads returns identical handle, 0 leaks.
  orb_sub_t race_sub = ORB_SUB_INITIALIZER;
  ASSERT_EQ(orb_sub_create(&race_sub, ORB_ID(orb_test)), ORB_OK);
  ASSERT_EQ(alloc_calls.load(), 3);

  constexpr int kThreads = 4;
  std::atomic<int> ready{0};
  std::atomic<bool> go{false};
  std::vector<void *> handles(kThreads, nullptr);
  std::vector<std::thread> workers;
  workers.reserve(kThreads);
  for (int t = 0; t < kThreads; ++t) {
    workers.emplace_back([&, t]() {
      ready.fetch_add(1, std::memory_order_acq_rel);
      while (!go.load(std::memory_order_acquire)) {
        std::this_thread::yield();
      }
      uevent_source_t s = orb_sub_event_source(race_sub);
      ASSERT_NE(s._handle, nullptr);
      handles[t] = s._handle;
    });
  }
  while (ready.load(std::memory_order_acquire) < kThreads) {
    std::this_thread::yield();
  }
  go.store(true, std::memory_order_release);
  for (auto &w : workers) {
    w.join();
  }
  for (int t = 1; t < kThreads; ++t) {
    ASSERT_EQ(handles[t], handles[0]);
  }

  orb_sub_destroy(&race_sub);
  orb_pub_destroy(&pub);
  ASSERT_EQ(alloc_calls.load(), free_calls.load());
}
