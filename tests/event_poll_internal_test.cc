/****************************************************************************
 *
 * Internal tests for umx::ev::EventPoll behavior.
 *
 ****************************************************************************/

#include <gtest/gtest.h>
#include <umx_ev/umx_ev.h>
#include <umx/topics/umx_test.h>
#include <umx/umx.h>

#include <atomic>
#include <chrono>
#include <thread>
#include <vector>

#include "event_poll.h"

namespace UmxTest {

namespace {

// Drain any initial data from a freshly created subscription.
void drain_initial(umx::ev::EventPoll &poll, umx::ev::EventSource *src,
                   umx_sub_t *sub) {
  umx::ev::EventSource *ready[1] = {nullptr};
  umx_test_s msg{};
  for (int i = 0; i < 8; ++i) {
    int n = poll.Wait(ready, 1, 0);
    if (n <= 0 || ready[0] != src) break;
    umx_sub_copy(*sub, &msg);
  }
}

}  // namespace

// ---- WaitZeroReturnsZeroWhenNoReadyData ----
TEST(EventPollInternalTest, WaitZeroReturnsZeroWhenNoReadyData) {
  umx_sub_t sub = UMX_SUB_INITIALIZER;
  EXPECT_EQ(umx_sub_create(&sub, UMX_ID(umx_test)), UMX_OK);
  ASSERT_NE(sub._handle, nullptr);

  umx::ev::EventPoll poll;
  umx_ev_source_t src = umx_sub_event_source(sub);
  ASSERT_NE(src._handle, nullptr);
  umx::ev::EventSource *es = reinterpret_cast<umx::ev::EventSource *>(src._handle);
  ASSERT_EQ(poll.Add(*es), UMX_EV_OK);
  drain_initial(poll, es, &sub);

  umx::ev::EventSource *ready[1] = {nullptr};
  EXPECT_EQ(poll.Wait(ready, 1, 0), 0);

  ASSERT_EQ(poll.Remove(*es), UMX_EV_OK);
  umx_sub_destroy(&sub);
}

// ---- WaitZeroReturnsReadyReceiverWhenDataArrives ----
TEST(EventPollInternalTest, WaitZeroReturnsReadyReceiverWhenDataArrives) {
  umx_pub_t pub = UMX_PUB_INITIALIZER;
  EXPECT_EQ(umx_pub_create(&pub, UMX_ID(umx_test)), UMX_OK);
  ASSERT_NE(pub._handle, nullptr);

  umx_sub_t sub = UMX_SUB_INITIALIZER;
  EXPECT_EQ(umx_sub_create(&sub, UMX_ID(umx_test)), UMX_OK);
  ASSERT_NE(sub._handle, nullptr);

  umx::ev::EventPoll poll;
  umx_ev_source_t src = umx_sub_event_source(sub);
  ASSERT_NE(src._handle, nullptr);
  umx::ev::EventSource *es = reinterpret_cast<umx::ev::EventSource *>(src._handle);
  ASSERT_EQ(poll.Add(*es), UMX_EV_OK);
  drain_initial(poll, es, &sub);

  umx_test_s msg{};
  msg.val = 321;
  ASSERT_EQ(umx_pub_publish(pub, &msg), UMX_OK);

  umx::ev::EventSource *ready[1] = {nullptr};
  const int n = poll.Wait(ready, 1, 0);
  ASSERT_EQ(n, 1);
  EXPECT_EQ(ready[0], es);

  EXPECT_EQ(umx_sub_copy(sub, &msg), UMX_OK);
  EXPECT_EQ(msg.val, 321);

  ASSERT_EQ(poll.Remove(*es), UMX_EV_OK);
  umx_sub_destroy(&sub);
  umx_pub_destroy(&pub);
}

// ---- WaitReturnsMultipleReadyReceivers ----
TEST(EventPollInternalTest, WaitReturnsMultipleReadyReceivers) {
  umx_pub_t pub = UMX_PUB_INITIALIZER;
  EXPECT_EQ(umx_pub_create(&pub, UMX_ID(umx_test)), UMX_OK);
  ASSERT_NE(pub._handle, nullptr);

  umx_sub_t first_sub = UMX_SUB_INITIALIZER;
  umx_sub_t second_sub = UMX_SUB_INITIALIZER;
  EXPECT_EQ(umx_sub_create(&first_sub, UMX_ID(umx_test)), UMX_OK);
  EXPECT_EQ(umx_sub_create(&second_sub, UMX_ID(umx_test)), UMX_OK);
  ASSERT_NE(first_sub._handle, nullptr);
  ASSERT_NE(second_sub._handle, nullptr);

  umx::ev::EventPoll poll;
  umx_ev_source_t src1 = umx_sub_event_source(first_sub);
  umx_ev_source_t src2 = umx_sub_event_source(second_sub);
  ASSERT_NE(src1._handle, nullptr);
  ASSERT_NE(src2._handle, nullptr);
  umx::ev::EventSource *es1 = reinterpret_cast<umx::ev::EventSource *>(src1._handle);
  umx::ev::EventSource *es2 = reinterpret_cast<umx::ev::EventSource *>(src2._handle);
  ASSERT_EQ(poll.Add(*es1), UMX_EV_OK);
  ASSERT_EQ(poll.Add(*es2), UMX_EV_OK);

  { umx::ev::EventSource *r[2] = {nullptr}; poll.Wait(r, 2, 0); }

  umx_test_s msg{};
  msg.val = 777;
  ASSERT_EQ(umx_pub_publish(pub, &msg), UMX_OK);

  umx::ev::EventSource *ready[2] = {nullptr, nullptr};
  const int n = poll.Wait(ready, 2, 0);
  ASSERT_EQ(n, 2);
  EXPECT_TRUE((ready[0] == es1 && ready[1] == es2) ||
              (ready[0] == es2 && ready[1] == es1));

  ASSERT_EQ(poll.Remove(*es1), UMX_EV_OK);
  ASSERT_EQ(poll.Remove(*es2), UMX_EV_OK);
  umx_sub_destroy(&first_sub);
  umx_sub_destroy(&second_sub);
  umx_pub_destroy(&pub);
}

// ---- WaitTruncatesReadyOutputToCapacity ----
TEST(EventPollInternalTest, WaitTruncatesReadyOutputToCapacity) {
  umx_pub_t pub = UMX_PUB_INITIALIZER;
  EXPECT_EQ(umx_pub_create(&pub, UMX_ID(umx_test)), UMX_OK);
  ASSERT_NE(pub._handle, nullptr);

  umx_sub_t first_sub = UMX_SUB_INITIALIZER;
  umx_sub_t second_sub = UMX_SUB_INITIALIZER;
  EXPECT_EQ(umx_sub_create(&first_sub, UMX_ID(umx_test)), UMX_OK);
  EXPECT_EQ(umx_sub_create(&second_sub, UMX_ID(umx_test)), UMX_OK);
  ASSERT_NE(first_sub._handle, nullptr);
  ASSERT_NE(second_sub._handle, nullptr);

  umx::ev::EventPoll poll;
  umx_ev_source_t src1 = umx_sub_event_source(first_sub);
  umx_ev_source_t src2 = umx_sub_event_source(second_sub);
  ASSERT_NE(src1._handle, nullptr);
  ASSERT_NE(src2._handle, nullptr);
  umx::ev::EventSource *es1 = reinterpret_cast<umx::ev::EventSource *>(src1._handle);
  umx::ev::EventSource *es2 = reinterpret_cast<umx::ev::EventSource *>(src2._handle);
  ASSERT_EQ(poll.Add(*es1), UMX_EV_OK);
  ASSERT_EQ(poll.Add(*es2), UMX_EV_OK);

  { umx::ev::EventSource *r[2] = {nullptr}; poll.Wait(r, 2, 0); }

  umx_test_s msg{};
  msg.val = 888;
  ASSERT_EQ(umx_pub_publish(pub, &msg), UMX_OK);

  umx::ev::EventSource *ready[1] = {nullptr};
  ASSERT_EQ(poll.Wait(ready, 1, 0), 1);
  ASSERT_TRUE(ready[0] == es1 || ready[0] == es2);
  EXPECT_EQ(umx_sub_copy(ready[0] == es1 ? first_sub : second_sub, &msg), UMX_OK);

  umx::ev::EventSource *remaining_ready[1] = {nullptr};
  ASSERT_EQ(poll.Wait(remaining_ready, 1, 0), 1);
  EXPECT_NE(remaining_ready[0], ready[0]);
  EXPECT_EQ(umx_sub_copy(remaining_ready[0] == es1 ? first_sub : second_sub, &msg), UMX_OK);

  ASSERT_EQ(poll.Remove(*es1), UMX_EV_OK);
  ASSERT_EQ(poll.Remove(*es2), UMX_EV_OK);
  umx_sub_destroy(&first_sub);
  umx_sub_destroy(&second_sub);
  umx_pub_destroy(&pub);
}

// ---- WaitAfterStopReturnsMinusOneOnce ----
TEST(EventPollInternalTest, WaitAfterStopReturnsMinusOneOnce) {
  umx_sub_t sub = UMX_SUB_INITIALIZER;
  EXPECT_EQ(umx_sub_create(&sub, UMX_ID(umx_test)), UMX_OK);
  ASSERT_NE(sub._handle, nullptr);

  umx::ev::EventPoll poll;
  umx_ev_source_t src = umx_sub_event_source(sub);
  ASSERT_NE(src._handle, nullptr);
  umx::ev::EventSource *es = reinterpret_cast<umx::ev::EventSource *>(src._handle);
  ASSERT_EQ(poll.Add(*es), UMX_EV_OK);
  drain_initial(poll, es, &sub);

  poll.Stop();

  umx::ev::EventSource *ready[1] = {nullptr};
  EXPECT_EQ(poll.Wait(ready, 1, 0), -1);
  EXPECT_EQ(poll.Wait(ready, 1, 0), 0);

  ASSERT_EQ(poll.Remove(*es), UMX_EV_OK);
  umx_sub_destroy(&sub);
}

// ---- WaitInterruptedByStopReturnsMinusOne ----
TEST(EventPollInternalTest, WaitInterruptedByStopReturnsMinusOne) {
  umx_sub_t sub = UMX_SUB_INITIALIZER;
  EXPECT_EQ(umx_sub_create(&sub, UMX_ID(umx_test)), UMX_OK);
  ASSERT_NE(sub._handle, nullptr);

  umx::ev::EventPoll poll;
  umx_ev_source_t src = umx_sub_event_source(sub);
  ASSERT_NE(src._handle, nullptr);
  umx::ev::EventSource *es = reinterpret_cast<umx::ev::EventSource *>(src._handle);
  ASSERT_EQ(poll.Add(*es), UMX_EV_OK);
  drain_initial(poll, es, &sub);

  std::atomic<int> wait_result{0};
  std::thread waiter([&]() {
    umx::ev::EventSource *ready[1] = {nullptr};
    wait_result = poll.Wait(ready, 1, -1);
  });

  std::this_thread::sleep_for(std::chrono::milliseconds(30));
  poll.Stop();

  waiter.join();
  EXPECT_EQ(wait_result.load(), -1);

  ASSERT_EQ(poll.Remove(*es), UMX_EV_OK);
  umx_sub_destroy(&sub);
}

// ---- AddPollableIsIdempotentForSamePoll ----
TEST(EventPollInternalTest, AddPollableIsIdempotentForSamePoll) {
  umx_sub_t sub = UMX_SUB_INITIALIZER;
  EXPECT_EQ(umx_sub_create(&sub, UMX_ID(umx_test)), UMX_OK);
  ASSERT_NE(sub._handle, nullptr);

  umx::ev::EventPoll poll;
  umx_ev_source_t src = umx_sub_event_source(sub);
  ASSERT_NE(src._handle, nullptr);
  umx::ev::EventSource *es = reinterpret_cast<umx::ev::EventSource *>(src._handle);
  EXPECT_EQ(poll.Add(*es), UMX_EV_OK);
  EXPECT_EQ(poll.Add(*es), UMX_EV_OK);
  EXPECT_EQ(poll.Remove(*es), UMX_EV_OK);
  EXPECT_EQ(poll.Remove(*es), UMX_EV_ERR_INVALID);
  umx_sub_destroy(&sub);
}

// ---- RemovePollableRejectsReceiverBoundToAnotherPoll ----
TEST(EventPollInternalTest, RemovePollableRejectsReceiverBoundToAnotherPoll) {
  umx_sub_t sub = UMX_SUB_INITIALIZER;
  EXPECT_EQ(umx_sub_create(&sub, UMX_ID(umx_test)), UMX_OK);
  ASSERT_NE(sub._handle, nullptr);

  umx::ev::EventPoll owner_poll;
  umx::ev::EventPoll other_poll;
  umx_ev_source_t src = umx_sub_event_source(sub);
  ASSERT_NE(src._handle, nullptr);
  umx::ev::EventSource *es = reinterpret_cast<umx::ev::EventSource *>(src._handle);

  ASSERT_EQ(owner_poll.Add(*es), UMX_EV_OK);
  EXPECT_EQ(other_poll.Remove(*es), UMX_EV_ERR_BUSY);
  ASSERT_EQ(owner_poll.Remove(*es), UMX_EV_OK);
  umx_sub_destroy(&sub);
}

// ---- DestroySubscriptionAfterUnbinding ----
TEST(EventPollInternalTest, DestroySubscriptionAfterUnbinding) {
  umx_sub_t sub = UMX_SUB_INITIALIZER;
  EXPECT_EQ(umx_sub_create(&sub, UMX_ID(umx_test)), UMX_OK);
  ASSERT_NE(sub._handle, nullptr);

  umx::ev::EventPoll poll;
  umx_ev_source_t src = umx_sub_event_source(sub);
  ASSERT_NE(src._handle, nullptr);
  umx::ev::EventSource *es = reinterpret_cast<umx::ev::EventSource *>(src._handle);
  ASSERT_EQ(poll.Add(*es), UMX_EV_OK);

  ASSERT_EQ(poll.Remove(*es), UMX_EV_OK);
  umx_sub_destroy(&sub);
  EXPECT_EQ(sub._handle, nullptr);
}

// ---- WaitRejectsZeroMaxReady ----
TEST(EventPollInternalTest, WaitRejectsZeroMaxReady) {
  umx::ev::EventPoll poll;
  umx::ev::EventSource *ready[1] = {nullptr};

  EXPECT_EQ(poll.Wait(ready, 0, 0), UMX_EV_ERR_INVALID);
}

// ---- WaitRejectsNullReadyArray ----
TEST(EventPollInternalTest, WaitRejectsNullReadyArray) {
  umx::ev::EventPoll poll;

  EXPECT_EQ(poll.Wait(nullptr, 1, 0), UMX_EV_ERR_INVALID);
}

// ---- WaitRejectsNegativeMaxReady ----
TEST(EventPollInternalTest, WaitRejectsNegativeMaxReady) {
  umx::ev::EventPoll poll;
  umx::ev::EventSource *ready[1] = {nullptr};

  EXPECT_EQ(poll.Wait(ready, -1, 0), UMX_EV_ERR_INVALID);
}

// ---- AddRemovePressureWithActivePublisher ----
TEST(EventPollInternalTest, AddRemovePressureWithActivePublisher) {
  umx_pub_t pub = UMX_PUB_INITIALIZER;
  EXPECT_EQ(umx_pub_create(&pub, UMX_ID(umx_test)), UMX_OK);
  ASSERT_NE(pub._handle, nullptr);

  umx_sub_t sub = UMX_SUB_INITIALIZER;
  EXPECT_EQ(umx_sub_create(&sub, UMX_ID(umx_test)), UMX_OK);
  ASSERT_NE(sub._handle, nullptr);

  std::atomic<bool> running{true};
  std::thread publisher([&]() {
    umx_test_s msg{};
    int v = 0;
    while (running.load(std::memory_order_relaxed)) {
      msg.val = ++v;
      umx_pub_publish(pub, &msg);
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  });

  umx::ev::EventPoll poll;
  umx::ev::EventSource *ready[1] = {nullptr};
  umx_ev_source_t src = umx_sub_event_source(sub);
  ASSERT_NE(src._handle, nullptr);
  umx::ev::EventSource *es = reinterpret_cast<umx::ev::EventSource *>(src._handle);
  ASSERT_NE(es, nullptr);
  umx_test_s msg{};

  for (int i = 0; i < 200; ++i) {
    ASSERT_EQ(poll.Add(*es), UMX_EV_OK);
    const int n = poll.Wait(ready, 1, 20);
    ASSERT_GE(n, 0);
    if (n > 0 && ready[0] == es) {
      ASSERT_EQ(umx_sub_copy(sub, &msg), UMX_OK);
    }
    ASSERT_EQ(poll.Remove(*es), UMX_EV_OK);
  }

  running = false;
  publisher.join();
  umx_sub_destroy(&sub);
  umx_pub_destroy(&pub);
}

// ---- PerEventTimeoutFiresWithoutData ----
TEST(EventPollInternalTest, PerEventTimeoutFiresWithoutData) {
  umx_sub_t sub = UMX_SUB_INITIALIZER;
  EXPECT_EQ(umx_sub_create(&sub, UMX_ID(umx_test)), UMX_OK);
  ASSERT_NE(sub._handle, nullptr);

  umx::ev::EventPoll poll;
  umx_ev_source_t src = umx_sub_event_source(sub);
  ASSERT_NE(src._handle, nullptr);
  umx::ev::EventSource *es = reinterpret_cast<umx::ev::EventSource *>(src._handle);
  ASSERT_EQ(poll.Add(*es), UMX_EV_OK);
  drain_initial(poll, es, &sub);

  ASSERT_EQ(poll.Remove(*es), UMX_EV_OK);
  ASSERT_EQ(poll.Add(*es, 50), UMX_EV_OK);

  umx::ev::EventSource *ready[1] = {nullptr};
  auto t0 = std::chrono::steady_clock::now();
  int n = poll.Wait(ready, 1, -1);
  auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                        std::chrono::steady_clock::now() - t0)
                        .count();

  ASSERT_EQ(n, 1);
  EXPECT_EQ(ready[0], es);
  EXPECT_GE(elapsed_ms, 30);
  EXPECT_LE(elapsed_ms, 200);

  EXPECT_EQ(poll.Wait(ready, 1, 0), 0);

  ASSERT_EQ(poll.Remove(*es), UMX_EV_OK);
  umx_sub_destroy(&sub);
}

// ---- PerEventTimeoutZeroMeansNoTimeout ----
TEST(EventPollInternalTest, PerEventTimeoutZeroMeansNoTimeout) {
  umx_sub_t sub = UMX_SUB_INITIALIZER;
  EXPECT_EQ(umx_sub_create(&sub, UMX_ID(umx_test)), UMX_OK);
  ASSERT_NE(sub._handle, nullptr);

  umx::ev::EventPoll poll;
  umx_ev_source_t src = umx_sub_event_source(sub);
  ASSERT_NE(src._handle, nullptr);
  umx::ev::EventSource *es = reinterpret_cast<umx::ev::EventSource *>(src._handle);
  ASSERT_EQ(poll.Add(*es, 0), UMX_EV_OK);
  drain_initial(poll, es, &sub);

  umx::ev::EventSource *ready[1] = {nullptr};
  EXPECT_EQ(poll.Wait(ready, 1, 0), 0);

  ASSERT_EQ(poll.Remove(*es), UMX_EV_OK);
  umx_sub_destroy(&sub);
}

// ---- CustomEventSourceFromC ----
TEST(EventPollInternalTest, CustomEventSourceFromC) {
  struct Ctx {
    std::atomic<bool> has_data{false};
  };
  Ctx ctx;

  auto ready_fn = [](void *p) -> bool {
    return static_cast<Ctx *>(p)->has_data.load();
  };

  umx_ev_source_t src = UMX_EV_SOURCE_INITIALIZER;
  umx_ev_source_create(&src, ready_fn, nullptr, nullptr, nullptr, &ctx);
  ASSERT_NE(src._handle, nullptr);

  umx::ev::EventPoll poll;
  ASSERT_EQ(poll.Add(*reinterpret_cast<umx::ev::EventSource *>(src._handle)), UMX_EV_OK);

  umx::ev::EventSource *ready[1] = {nullptr};
  EXPECT_EQ(poll.Wait(ready, 1, 0), 0);

  ctx.has_data = true;
  umx_ev_source_notify(&src);

  ASSERT_EQ(poll.Wait(ready, 1, 100), 1);
  EXPECT_EQ(ready[0], reinterpret_cast<umx::ev::EventSource *>(src._handle));

  ctx.has_data = false;
  EXPECT_EQ(poll.Wait(ready, 1, 0), 0);

  EXPECT_EQ(poll.Remove(*reinterpret_cast<umx::ev::EventSource *>(src._handle)), UMX_EV_OK);
  umx_ev_source_destroy(&src);
}

// ---- AddSourceAlreadyReady ----
TEST(EventPollInternalTest, AddSourceAlreadyReady) {
  umx_pub_t pub = UMX_PUB_INITIALIZER;
  EXPECT_EQ(umx_pub_create(&pub, UMX_ID(umx_test)), UMX_OK);
  ASSERT_NE(pub._handle, nullptr);

  umx_sub_t sub = UMX_SUB_INITIALIZER;
  EXPECT_EQ(umx_sub_create(&sub, UMX_ID(umx_test)), UMX_OK);
  ASSERT_NE(sub._handle, nullptr);

  // Clear any stale data so the source is not initially ready.
  umx_test_s tmp{};
  umx_sub_copy(sub, &tmp);

  umx_ev_source_t src = umx_sub_event_source(sub);
  ASSERT_NE(src._handle, nullptr);
  umx::ev::EventSource *es = reinterpret_cast<umx::ev::EventSource *>(src._handle);

  // Publish data BEFORE adding to poll.
  umx_test_s msg{};
  msg.val = 42;
  ASSERT_EQ(umx_pub_publish(pub, &msg), UMX_OK);

  // Add should detect the source is already ready and place it in ready_set_.
  umx::ev::EventPoll poll;
  ASSERT_EQ(poll.Add(*es), UMX_EV_OK);
  EXPECT_TRUE(es->is_ready());

  // Wait should return 1 immediately.
  umx::ev::EventSource *ready[1] = {nullptr};
  EXPECT_EQ(poll.Wait(ready, 1, 0), 1);
  EXPECT_EQ(ready[0], es);

  ASSERT_EQ(poll.Remove(*es), UMX_EV_OK);
  umx_sub_destroy(&sub);
  umx_pub_destroy(&pub);
}

// ---- WaitStarvationOneAlwaysReady ----
TEST(EventPollInternalTest, WaitStarvationOneAlwaysReady) {
  umx_pub_t pub = UMX_PUB_INITIALIZER;
  EXPECT_EQ(umx_pub_create(&pub, UMX_ID(umx_test)), UMX_OK);
  ASSERT_NE(pub._handle, nullptr);

  umx_sub_t sub1 = UMX_SUB_INITIALIZER;
  umx_sub_t sub2 = UMX_SUB_INITIALIZER;
  umx_sub_t sub3 = UMX_SUB_INITIALIZER;
  EXPECT_EQ(umx_sub_create(&sub1, UMX_ID(umx_test)), UMX_OK);
  EXPECT_EQ(umx_sub_create(&sub2, UMX_ID(umx_test)), UMX_OK);
  EXPECT_EQ(umx_sub_create(&sub3, UMX_ID(umx_test)), UMX_OK);
  ASSERT_NE(sub1._handle, nullptr);
  ASSERT_NE(sub2._handle, nullptr);
  ASSERT_NE(sub3._handle, nullptr);

  umx_ev_source_t src1 = umx_sub_event_source(sub1);
  umx_ev_source_t src2 = umx_sub_event_source(sub2);
  umx_ev_source_t src3 = umx_sub_event_source(sub3);
  ASSERT_NE(src1._handle, nullptr);
  ASSERT_NE(src2._handle, nullptr);
  ASSERT_NE(src3._handle, nullptr);
  umx::ev::EventSource *es1 = reinterpret_cast<umx::ev::EventSource *>(src1._handle);
  umx::ev::EventSource *es2 = reinterpret_cast<umx::ev::EventSource *>(src2._handle);
  umx::ev::EventSource *es3 = reinterpret_cast<umx::ev::EventSource *>(src3._handle);

  umx::ev::EventPoll poll;
  ASSERT_EQ(poll.Add(*es1), UMX_EV_OK);
  ASSERT_EQ(poll.Add(*es2), UMX_EV_OK);
  ASSERT_EQ(poll.Add(*es3), UMX_EV_OK);

  // Drain all initial data.
  umx_test_s tmp{};
  umx_sub_copy(sub1, &tmp);
  umx_sub_copy(sub2, &tmp);
  umx_sub_copy(sub3, &tmp);
  { umx::ev::EventSource *r[3] = {}; poll.Wait(r, 3, 0); }

  // Publish: all three subscribers receive the update.
  umx_test_s msg{};
  msg.val = 111;
  ASSERT_EQ(umx_pub_publish(pub, &msg), UMX_OK);

  // Consume data on sources 2 and 3 so only source 1 remains ready.
  umx_sub_copy(sub2, &tmp);
  umx_sub_copy(sub3, &tmp);

  // Wait should return only 1 (source 1).
  umx::ev::EventSource *ready[3] = {nullptr, nullptr, nullptr};
  EXPECT_EQ(poll.Wait(ready, 3, 0), 1);
  EXPECT_EQ(ready[0], es1);

  // Consume source 1.
  umx_sub_copy(sub1, &tmp);

  // Second Wait should return 0 (all consumed).
  EXPECT_EQ(poll.Wait(ready, 3, 0), 0);

  ASSERT_EQ(poll.Remove(*es1), UMX_EV_OK);
  ASSERT_EQ(poll.Remove(*es2), UMX_EV_OK);
  ASSERT_EQ(poll.Remove(*es3), UMX_EV_OK);
  umx_sub_destroy(&sub1);
  umx_sub_destroy(&sub2);
  umx_sub_destroy(&sub3);
  umx_pub_destroy(&pub);
}

// ---- ManySourcesAllReady ----
TEST(EventPollInternalTest, ManySourcesAllReady) {
  umx_pub_t pub = UMX_PUB_INITIALIZER;
  EXPECT_EQ(umx_pub_create(&pub, UMX_ID(umx_test)), UMX_OK);
  ASSERT_NE(pub._handle, nullptr);

  constexpr int kN = 30;
  std::vector<umx_sub_t> subs(kN);
  std::vector<umx_ev_source_t> srcs(kN);
  std::vector<umx::ev::EventSource *> sources(kN, nullptr);

  for (int i = 0; i < kN; ++i) {
    EXPECT_EQ(umx_sub_create(&subs[i], UMX_ID(umx_test)), UMX_OK);
    ASSERT_NE(subs[i]._handle, nullptr);
    srcs[i] = umx_sub_event_source(subs[i]);
    ASSERT_NE(srcs[i]._handle, nullptr);
    sources[i] = reinterpret_cast<umx::ev::EventSource *>(srcs[i]._handle);
  }

  umx::ev::EventPoll poll;
  for (int i = 0; i < kN; ++i) {
    ASSERT_EQ(poll.Add(*sources[i]), UMX_EV_OK);
  }

  // Drain initial data on all subscriptions.
  umx_test_s tmp{};
  for (int i = 0; i < kN; ++i) {
    umx_sub_copy(subs[i], &tmp);
  }
  { umx::ev::EventSource *r[30] = {}; poll.Wait(r, 30, 0); }

  // Publish once: all 30 subscriptions receive the update.
  umx_test_s msg{};
  msg.val = 999;
  ASSERT_EQ(umx_pub_publish(pub, &msg), UMX_OK);

  // All 30 should be ready.
  umx::ev::EventSource *ready[30] = {};
  EXPECT_EQ(poll.Wait(ready, 30, 100), 30);

  // Consume all 30.
  for (int i = 0; i < kN; ++i) {
    umx_sub_copy(subs[i], &tmp);
  }

  // Second Wait should return 0 (all consumed).
  EXPECT_EQ(poll.Wait(ready, 30, 0), 0);

  for (int i = 0; i < kN; ++i) {
    ASSERT_EQ(poll.Remove(*sources[i]), UMX_EV_OK);
  }
  for (int i = 0; i < kN; ++i) {
    umx_sub_destroy(&subs[i]);
  }
  umx_pub_destroy(&pub);
}

// ---- RemoveWhileWaitBlocked ----
TEST(EventPollInternalTest, RemoveWhileWaitBlocked) {
  umx_sub_t sub = UMX_SUB_INITIALIZER;
  EXPECT_EQ(umx_sub_create(&sub, UMX_ID(umx_test)), UMX_OK);
  ASSERT_NE(sub._handle, nullptr);

  umx::ev::EventPoll poll;
  umx_ev_source_t src = umx_sub_event_source(sub);
  ASSERT_NE(src._handle, nullptr);
  umx::ev::EventSource *es = reinterpret_cast<umx::ev::EventSource *>(src._handle);
  ASSERT_EQ(poll.Add(*es), UMX_EV_OK);
  drain_initial(poll, es, &sub);

  std::atomic<int> wait_result{99};
  std::thread waiter([&]() {
    umx::ev::EventSource *ready[1] = {nullptr};
    wait_result = poll.Wait(ready, 1, -1);
  });

  std::this_thread::sleep_for(std::chrono::milliseconds(30));
  ASSERT_EQ(poll.Remove(*es), UMX_EV_OK);
  // Remove does not notify the condition variable; call Stop to wake
  // the blocked Wait thread.
  poll.Stop();

  waiter.join();
  EXPECT_EQ(wait_result.load(), -1);
  umx_sub_destroy(&sub);
}

// ---- StopCalledTwice ----
TEST(EventPollInternalTest, StopCalledTwice) {
  umx_sub_t sub = UMX_SUB_INITIALIZER;
  EXPECT_EQ(umx_sub_create(&sub, UMX_ID(umx_test)), UMX_OK);
  ASSERT_NE(sub._handle, nullptr);

  umx::ev::EventPoll poll;
  umx_ev_source_t src = umx_sub_event_source(sub);
  ASSERT_NE(src._handle, nullptr);
  umx::ev::EventSource *es = reinterpret_cast<umx::ev::EventSource *>(src._handle);
  ASSERT_EQ(poll.Add(*es), UMX_EV_OK);
  drain_initial(poll, es, &sub);

  // Calling Stop twice should be safe.
  poll.Stop();
  poll.Stop();

  // First Wait sees stop_ == true, returns -1, clears stop_.
  umx::ev::EventSource *ready[1] = {nullptr};
  EXPECT_EQ(poll.Wait(ready, 1, 0), -1);

  // Second Wait: stop_ is now false, no ready data -> returns 0.
  EXPECT_EQ(poll.Wait(ready, 1, 0), 0);

  ASSERT_EQ(poll.Remove(*es), UMX_EV_OK);
  umx_sub_destroy(&sub);
}

// ---- PerEventTimeoutWithConcurrentNotify ----
TEST(EventPollInternalTest, PerEventTimeoutWithConcurrentNotify) {
  umx_pub_t pub = UMX_PUB_INITIALIZER;
  EXPECT_EQ(umx_pub_create(&pub, UMX_ID(umx_test)), UMX_OK);
  ASSERT_NE(pub._handle, nullptr);

  umx_sub_t sub = UMX_SUB_INITIALIZER;
  EXPECT_EQ(umx_sub_create(&sub, UMX_ID(umx_test)), UMX_OK);
  ASSERT_NE(sub._handle, nullptr);

  umx::ev::EventPoll poll;
  umx_ev_source_t src = umx_sub_event_source(sub);
  ASSERT_NE(src._handle, nullptr);
  umx::ev::EventSource *es = reinterpret_cast<umx::ev::EventSource *>(src._handle);
  ASSERT_EQ(poll.Add(*es), UMX_EV_OK);
  drain_initial(poll, es, &sub);

  ASSERT_EQ(poll.Remove(*es), UMX_EV_OK);
  // Re-add with a 50 ms per-event timeout.
  ASSERT_EQ(poll.Add(*es, 50), UMX_EV_OK);

  auto t0 = std::chrono::steady_clock::now();

  // Thread publishes after 20 ms, which notifies the poll.
  std::thread notifier([&]() {
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    umx_test_s msg{};
    msg.val = 777;
    umx_pub_publish(pub, &msg);
  });

  umx::ev::EventSource *ready[1] = {nullptr};
  int n = poll.Wait(ready, 1, -1);
  auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                        std::chrono::steady_clock::now() - t0)
                        .count();

  notifier.join();

  ASSERT_EQ(n, 1);
  EXPECT_EQ(ready[0], es);
  // Should return well before the 50 ms per-event timeout fires.
  EXPECT_LT(elapsed_ms, 40);

  ASSERT_EQ(poll.Remove(*es), UMX_EV_OK);
  umx_sub_destroy(&sub);
  umx_pub_destroy(&pub);
}

}  // namespace UmxTest
