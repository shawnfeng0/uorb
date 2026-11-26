/****************************************************************************
 *
 * UMX + umx_ev EventSource integration tests.
 *
 ****************************************************************************/

#include <gtest/gtest.h>
#include <umx_ev/umx_ev.h>
#include <umx/topics/umx_test.h>
#include <umx/topics/umx_test_medium.h>
#include <umx/umx.h>

#include <chrono>
#include <thread>

// ---- umx_sub_event_source ----

TEST(UmxEventSourceTest, EventSourceFromSubscriber) {
  umx_sub_t sub = UMX_SUB_INITIALIZER;
  EXPECT_EQ(umx_sub_create(&sub, UMX_ID(umx_test)), UMX_OK);
  ASSERT_NE(sub._handle, nullptr);

  umx_ev_source_t src = umx_sub_event_source(sub);
  ASSERT_NE(src._handle, nullptr);

  // Calling umx_ev_source_destroy() on a borrowed subscriber source must be a
  // safe no-op (resets handle without deleting ReceiverLocal).
  umx_ev_source_destroy(&src);
  EXPECT_EQ(src._handle, nullptr);

  // Subscriber must remain valid and usable afterwards.
  umx_ev_source_t src2 = umx_sub_event_source(sub);
  EXPECT_NE(src2._handle, nullptr);

  umx_sub_destroy(&sub);
}

TEST(UmxEventSourceTest, EventSourceFromNullSubscriberReturnsEmpty) {
  umx_sub_t empty_sub = UMX_SUB_INITIALIZER;
  umx_ev_source_t src = umx_sub_event_source(empty_sub);
  EXPECT_EQ(src._handle, nullptr);
}

// ---- Source lifecycle with umx_ev_add/remove ----

TEST(UmxEventSourceTest, SourceAddRemoveLoop) {
  umx_sub_t sub = UMX_SUB_INITIALIZER;
  EXPECT_EQ(umx_sub_create(&sub, UMX_ID(umx_test)), UMX_OK);
  ASSERT_NE(sub._handle, nullptr);

  umx_ev_source_t src = umx_sub_event_source(sub);
  ASSERT_NE(src._handle, nullptr);

  umx_ev_t base = UMX_EV_INITIALIZER;
  ASSERT_EQ(umx_ev_create(&base), 0);
  ASSERT_NE(base._handle, nullptr);

  // Add, loop (no data), remove — should work repeatedly
  for (int i = 0; i < 5; ++i) {
    ASSERT_EQ(umx_ev_add(&base, &src, 0), 0);
    umx_ev_source_t ready[1] = {UMX_EV_SOURCE_INITIALIZER};
    umx_ev_loop(&base, ready, 1, 0);
    ASSERT_EQ(umx_ev_remove(&base, &src), 0);
  }

  umx_ev_destroy(&base);
  umx_sub_destroy(&sub);
}

// ---- Publish triggers source ready ----

TEST(UmxEventSourceTest, PublishTriggersReady) {
  umx_pub_t pub = UMX_PUB_INITIALIZER;
  EXPECT_EQ(umx_pub_create(&pub, UMX_ID(umx_test)), UMX_OK);
  ASSERT_NE(pub._handle, nullptr);

  umx_sub_t sub = UMX_SUB_INITIALIZER;
  EXPECT_EQ(umx_sub_create(&sub, UMX_ID(umx_test)), UMX_OK);
  ASSERT_NE(sub._handle, nullptr);

  // Drain initial data
  umx_test_s drain{};
  for (int i = 0; i < 8 && umx_sub_check_update(sub); ++i) {
    umx_sub_copy(sub, &drain);
  }

  umx_ev_source_t src = umx_sub_event_source(sub);
  ASSERT_NE(src._handle, nullptr);

  umx_ev_t base = UMX_EV_INITIALIZER;
  ASSERT_EQ(umx_ev_create(&base), 0);
  ASSERT_NE(base._handle, nullptr);
  ASSERT_EQ(umx_ev_add(&base, &src, 0), 0);

  // No data initially
  umx_ev_source_t ready[1] = {UMX_EV_SOURCE_INITIALIZER};
  EXPECT_EQ(umx_ev_loop(&base, ready, 1, 0), 0);

  // Publish
  umx_test_s msg{};
  msg.val = 42;
  ASSERT_EQ(umx_pub_publish(pub, &msg), UMX_OK);

  // Loop should return the source
  ASSERT_EQ(umx_ev_loop(&base, ready, 1, 100), 1);
  EXPECT_EQ(ready[0]._handle, src._handle);

  // Copy data
  ASSERT_EQ(umx_sub_copy(sub, &msg), UMX_OK);
  EXPECT_EQ(msg.val, 42);

  // No more data
  EXPECT_EQ(umx_ev_loop(&base, ready, 1, 0), 0);

  ASSERT_EQ(umx_ev_remove(&base, &src), 0);
  umx_ev_destroy(&base);
  umx_sub_destroy(&sub);
  umx_pub_destroy(&pub);
}

// ---- Publish from another thread wakes blocking loop ----

TEST(UmxEventSourceTest, PublishFromThreadWakesBlockingLoop) {
  umx_pub_t pub = UMX_PUB_INITIALIZER;
  EXPECT_EQ(umx_pub_create(&pub, UMX_ID(umx_test)), UMX_OK);
  ASSERT_NE(pub._handle, nullptr);

  umx_sub_t sub = UMX_SUB_INITIALIZER;
  EXPECT_EQ(umx_sub_create(&sub, UMX_ID(umx_test)), UMX_OK);
  ASSERT_NE(sub._handle, nullptr);

  // Drain initial data
  umx_test_s drain{};
  for (int i = 0; i < 8 && umx_sub_check_update(sub); ++i) {
    umx_sub_copy(sub, &drain);
  }

  umx_ev_source_t src = umx_sub_event_source(sub);
  ASSERT_NE(src._handle, nullptr);

  umx_ev_t base = UMX_EV_INITIALIZER;
  ASSERT_EQ(umx_ev_create(&base), 0);
  ASSERT_NE(base._handle, nullptr);
  ASSERT_EQ(umx_ev_add(&base, &src, 0), 0);

  std::thread publisher([&]() {
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    umx_test_s msg{};
    msg.val = 99;
    umx_pub_publish(pub, &msg);
  });

  umx_ev_source_t ready[1] = {UMX_EV_SOURCE_INITIALIZER};
  auto t0 = std::chrono::steady_clock::now();
  ASSERT_EQ(umx_ev_loop(&base, ready, 1, -1), 1);
  auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
                     std::chrono::steady_clock::now() - t0)
                     .count();
  EXPECT_GE(elapsed, 25);
  EXPECT_EQ(ready[0]._handle, src._handle);

  publisher.join();

  ASSERT_EQ(umx_ev_remove(&base, &src), 0);
  umx_ev_destroy(&base);
  umx_sub_destroy(&sub);
  umx_pub_destroy(&pub);
}

// ---- Multiple topics with separate sources ----

TEST(UmxEventSourceTest, MultipleTopicsMultipleSources) {
  umx_pub_t pub1 = UMX_PUB_INITIALIZER;
  umx_pub_t pub2 = UMX_PUB_INITIALIZER;
  EXPECT_EQ(umx_pub_create(&pub1, UMX_ID(umx_test)), UMX_OK);
  EXPECT_EQ(umx_pub_create(&pub2, UMX_ID(umx_test_medium)), UMX_OK);
  ASSERT_NE(pub1._handle, nullptr);
  ASSERT_NE(pub2._handle, nullptr);

  umx_sub_t sub1 = UMX_SUB_INITIALIZER;
  umx_sub_t sub2 = UMX_SUB_INITIALIZER;
  EXPECT_EQ(umx_sub_create(&sub1, UMX_ID(umx_test)), UMX_OK);
  EXPECT_EQ(umx_sub_create(&sub2, UMX_ID(umx_test_medium)), UMX_OK);
  ASSERT_NE(sub1._handle, nullptr);
  ASSERT_NE(sub2._handle, nullptr);

  // Drain initial data
  umx_test_s drain1{};
  umx_test_medium_s drain2{};
  for (int i = 0; i < 8 && umx_sub_check_update(sub1); ++i) umx_sub_copy(sub1, &drain1);
  for (int i = 0; i < 8 && umx_sub_check_update(sub2); ++i) umx_sub_copy(sub2, &drain2);

  umx_ev_source_t src1 = umx_sub_event_source(sub1);
  umx_ev_source_t src2 = umx_sub_event_source(sub2);
  ASSERT_NE(src1._handle, nullptr);
  ASSERT_NE(src2._handle, nullptr);

  umx_ev_t base = UMX_EV_INITIALIZER;
  ASSERT_EQ(umx_ev_create(&base), 0);
  ASSERT_NE(base._handle, nullptr);
  ASSERT_EQ(umx_ev_add(&base, &src1, 0), 0);
  ASSERT_EQ(umx_ev_add(&base, &src2, 0), 0);

  // Publish to topic 1 only
  umx_test_s msg1{};
  msg1.val = 111;
  umx_pub_publish(pub1, &msg1);

  umx_ev_source_t ready[2] = {UMX_EV_SOURCE_INITIALIZER};
  int n = umx_ev_loop(&base, ready, 2, 100);
  ASSERT_EQ(n, 1);
  EXPECT_EQ(ready[0]._handle, src1._handle);
  // Copy to clear readiness
  umx_test_s recv1{};
  umx_sub_copy(sub1, &recv1);

  // Publish to topic 2 only
  umx_test_medium_s msg2{};
  msg2.val = 222;
  umx_pub_publish(pub2, &msg2);

  n = umx_ev_loop(&base, ready, 2, 100);
  ASSERT_EQ(n, 1);
  EXPECT_EQ(ready[0]._handle, src2._handle);
  // Copy to clear readiness
  umx_test_medium_s recv2{};
  umx_sub_copy(sub2, &recv2);

  // Publish to both
  msg1.val = 333;
  umx_pub_publish(pub1, &msg1);
  msg2.val = 444;
  umx_pub_publish(pub2, &msg2);

  n = umx_ev_loop(&base, ready, 2, 100);
  ASSERT_EQ(n, 2);

  ASSERT_EQ(umx_ev_remove(&base, &src1), 0);
  ASSERT_EQ(umx_ev_remove(&base, &src2), 0);
  umx_ev_destroy(&base);
  umx_sub_destroy(&sub1);
  umx_sub_destroy(&sub2);
  umx_pub_destroy(&pub1);
  umx_pub_destroy(&pub2);
}

// ---- Full lifecycle: add, publish, copy, remove across cycles ----

TEST(UmxEventSourceTest, FullLifecycleMultipleCycles) {
  umx_pub_t pub = UMX_PUB_INITIALIZER;
  EXPECT_EQ(umx_pub_create(&pub, UMX_ID(umx_test)), UMX_OK);
  ASSERT_NE(pub._handle, nullptr);

  umx_sub_t sub = UMX_SUB_INITIALIZER;
  EXPECT_EQ(umx_sub_create(&sub, UMX_ID(umx_test)), UMX_OK);
  ASSERT_NE(sub._handle, nullptr);

  // Drain initial data
  umx_test_s drain{};
  for (int i = 0; i < 8 && umx_sub_check_update(sub); ++i) umx_sub_copy(sub, &drain);

  umx_ev_t base = UMX_EV_INITIALIZER;
  ASSERT_EQ(umx_ev_create(&base), 0);
  ASSERT_NE(base._handle, nullptr);

  for (int cycle = 0; cycle < 10; ++cycle) {
    umx_ev_source_t src = umx_sub_event_source(sub);
    ASSERT_NE(src._handle, nullptr);
    ASSERT_EQ(umx_ev_add(&base, &src, 0), 0);

    umx_test_s msg{};
    msg.val = cycle * 10;
    ASSERT_EQ(umx_pub_publish(pub, &msg), UMX_OK);

    umx_ev_source_t ready[1] = {UMX_EV_SOURCE_INITIALIZER};
    ASSERT_EQ(umx_ev_loop(&base, ready, 1, 100), 1);
    EXPECT_EQ(ready[0]._handle, src._handle);

    ASSERT_EQ(umx_sub_copy(sub, &msg), UMX_OK);
    EXPECT_EQ(msg.val, cycle * 10);

    ASSERT_EQ(umx_ev_remove(&base, &src), 0);
  }

  umx_ev_destroy(&base);
  umx_sub_destroy(&sub);
  umx_pub_destroy(&pub);
}

// ---- Multi-instance publisher + subscriber ----

TEST(UmxEventSourceTest, MultiInstanceEventSource) {
  unsigned instance0 = 0;
  unsigned instance1 = 0;
  umx_pub_t pub0 = UMX_PUB_INITIALIZER;
  umx_pub_t pub1 = UMX_PUB_INITIALIZER;
  ASSERT_EQ(umx_pub_create_multi(&pub0, UMX_ID(umx_test), &instance0), UMX_OK);
  ASSERT_NE(pub0._handle, nullptr);
  ASSERT_EQ(instance0, 0u);

  ASSERT_EQ(umx_pub_create_multi(&pub1, UMX_ID(umx_test), &instance1), UMX_OK);
  ASSERT_NE(pub1._handle, nullptr);
  ASSERT_EQ(instance1, 1u);

  umx_sub_t sub_multi = UMX_SUB_INITIALIZER;
  ASSERT_EQ(umx_sub_create_multi(&sub_multi, UMX_ID(umx_test), 1), UMX_OK);
  ASSERT_NE(sub_multi._handle, nullptr);

  umx_test_s drain{};
  for (int i = 0; i < 8 && umx_sub_check_update(sub_multi); ++i) {
    umx_sub_copy(sub_multi, &drain);
  }

  umx_ev_source_t src = umx_sub_event_source(sub_multi);
  ASSERT_NE(src._handle, nullptr);

  umx_ev_t base = UMX_EV_INITIALIZER;
  ASSERT_EQ(umx_ev_create(&base), 0);
  ASSERT_NE(base._handle, nullptr);
  ASSERT_EQ(umx_ev_add(&base, &src, 0), 0);

  umx_test_s msg{};
  msg.val = 777;
  ASSERT_EQ(umx_pub_publish(pub1, &msg), UMX_OK);

  umx_ev_source_t ready[1] = {UMX_EV_SOURCE_INITIALIZER};
  ASSERT_EQ(umx_ev_loop(&base, ready, 1, 100), 1);
  EXPECT_EQ(ready[0]._handle, src._handle);

  umx_test_s recv{};
  ASSERT_EQ(umx_sub_copy(sub_multi, &recv), UMX_OK);
  EXPECT_EQ(recv.val, 777);

  msg.val = 888;
  ASSERT_EQ(umx_pub_publish(pub0, &msg), UMX_OK);
  EXPECT_EQ(umx_ev_loop(&base, ready, 1, 0), 0);

  ASSERT_EQ(umx_ev_remove(&base, &src), 0);
  umx_ev_destroy(&base);
  umx_sub_destroy(&sub_multi);
  umx_pub_destroy(&pub1);
  umx_pub_destroy(&pub0);
}

// ---- Burst publish coalescing: 1000 messages, one event ----

TEST(UmxEventSourceTest, BurstPublishCoalescing) {
  umx_pub_t pub = UMX_PUB_INITIALIZER;
  EXPECT_EQ(umx_pub_create(&pub, UMX_ID(umx_test)), UMX_OK);
  ASSERT_NE(pub._handle, nullptr);

  umx_sub_t sub = UMX_SUB_INITIALIZER;
  EXPECT_EQ(umx_sub_create(&sub, UMX_ID(umx_test)), UMX_OK);
  ASSERT_NE(sub._handle, nullptr);

  umx_test_s drain{};
  for (int i = 0; i < 8 && umx_sub_check_update(sub); ++i) {
    umx_sub_copy(sub, &drain);
  }

  umx_ev_source_t src = umx_sub_event_source(sub);
  ASSERT_NE(src._handle, nullptr);

  umx_ev_t base = UMX_EV_INITIALIZER;
  ASSERT_EQ(umx_ev_create(&base), 0);
  ASSERT_NE(base._handle, nullptr);
  ASSERT_EQ(umx_ev_add(&base, &src, 0), 0);

  const int burst_count = 1000;
  const int last_val = burst_count - 1;
  umx_test_s msg{};
  for (int i = 0; i < burst_count; ++i) {
    msg.val = i;
    ASSERT_EQ(umx_pub_publish(pub, &msg), UMX_OK);
  }

  umx_ev_source_t ready[1] = {UMX_EV_SOURCE_INITIALIZER};
  int n = umx_ev_loop(&base, ready, 1, 0);
  EXPECT_GE(n, 1);

  umx_test_s recv{};
  ASSERT_EQ(umx_sub_copy(sub, &recv), UMX_OK);
  EXPECT_EQ(recv.val, last_val);

  ASSERT_EQ(umx_ev_remove(&base, &src), 0);
  umx_ev_destroy(&base);
  umx_sub_destroy(&sub);
  umx_pub_destroy(&pub);
}

// ---- Fan-out: one publication, 50 subscribers ----

TEST(UmxEventSourceTest, FanOutManySubscribers) {
  constexpr int kN = 50;

  umx_pub_t pub = UMX_PUB_INITIALIZER;
  EXPECT_EQ(umx_pub_create(&pub, UMX_ID(umx_test)), UMX_OK);
  ASSERT_NE(pub._handle, nullptr);

  umx_sub_t subs[kN];
  for (int i = 0; i < kN; ++i) {
    subs[i] = UMX_SUB_INITIALIZER;
    ASSERT_EQ(umx_sub_create(&subs[i], UMX_ID(umx_test)), UMX_OK);
    ASSERT_NE(subs[i]._handle, nullptr);
  }

  umx_test_s drain{};
  for (int i = 0; i < kN; ++i) {
    for (int j = 0; j < 8 && umx_sub_check_update(subs[i]); ++j) {
      umx_sub_copy(subs[i], &drain);
    }
  }

  umx_ev_source_t srcs[kN];
  for (int i = 0; i < kN; ++i) {
    srcs[i] = umx_sub_event_source(subs[i]);
    ASSERT_NE(srcs[i]._handle, nullptr);
  }

  umx_ev_t base = UMX_EV_INITIALIZER;
  ASSERT_EQ(umx_ev_create(&base), 0);
  ASSERT_NE(base._handle, nullptr);
  for (int i = 0; i < kN; ++i) {
    ASSERT_EQ(umx_ev_add(&base, &srcs[i], 0), 0);
  }

  umx_test_s msg{};
  msg.val = 12345;
  ASSERT_EQ(umx_pub_publish(pub, &msg), UMX_OK);

  umx_ev_source_t ready[kN];
  for (int i = 0; i < kN; ++i) ready[i] = UMX_EV_SOURCE_INITIALIZER;
  int n = umx_ev_loop(&base, ready, kN, 100);
  ASSERT_EQ(n, kN);

  for (int i = 0; i < kN; ++i) {
    bool matched = false;
    for (int j = 0; j < kN; ++j) {
      if (ready[i]._handle == srcs[j]._handle) {
        umx_test_s recv{};
        ASSERT_EQ(umx_sub_copy(subs[j], &recv), UMX_OK);
        EXPECT_EQ(recv.val, 12345);
        matched = true;
        break;
      }
    }
    EXPECT_TRUE(matched);
  }

  for (int i = 0; i < kN; ++i) {
    ASSERT_EQ(umx_ev_remove(&base, &srcs[i]), 0);
  }
  umx_ev_destroy(&base);
  for (int i = 0; i < kN; ++i) {
    umx_sub_destroy(&subs[i]);
  }
  umx_pub_destroy(&pub);
}
