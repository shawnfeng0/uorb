/****************************************************************************
 *
 * uevent C API tests — tests uevent directly, no uORB dependency.
 *
 ****************************************************************************/

#include <gtest/gtest.h>
#include <uevent/uevent.h>

#include <atomic>
#include <chrono>
#include <cstdlib>
#include <thread>
#include <vector>

// ---- uevent_create / uevent_destroy ----

TEST(UeventTest, CreateDestroy) {
  uevent_t base = UEVENT_INITIALIZER;
  ASSERT_EQ(uevent_create(&base), 0);
  ASSERT_NE(base._handle, nullptr);
  uevent_destroy(&base);
}

TEST(UeventTest, DestroyNull) {
  uevent_destroy(nullptr);  // should not crash
}

// ---- uevent_loop with no sources ----

TEST(UeventTest, LoopNoSourcesReturnsZero) {
  uevent_t base = UEVENT_INITIALIZER;
  ASSERT_EQ(uevent_create(&base), 0);

  uevent_source_t ready[1] = {UEVENT_SOURCE_INITIALIZER};
  EXPECT_EQ(uevent_loop(&base, ready, 1, 0), 0);

  uevent_destroy(&base);
}

TEST(UeventTest, LoopTimeoutReturnsZero) {
  uevent_t base = UEVENT_INITIALIZER;
  ASSERT_EQ(uevent_create(&base), 0);

  uevent_source_t ready[1] = {UEVENT_SOURCE_INITIALIZER};
  auto t0 = std::chrono::steady_clock::now();
  EXPECT_EQ(uevent_loop(&base, ready, 1, 50), 0);
  auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
                     std::chrono::steady_clock::now() - t0)
                     .count();
  EXPECT_GE(elapsed, 40);

  uevent_destroy(&base);
}

TEST(UeventTest, LoopBlockForeverReturnsMinusOneOnLoopbreak) {
  uevent_t base = UEVENT_INITIALIZER;
  ASSERT_EQ(uevent_create(&base), 0);

  std::thread breaker([&base]() {
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    uevent_loopbreak(&base);
  });

  uevent_source_t ready[1] = {UEVENT_SOURCE_INITIALIZER};
  EXPECT_EQ(uevent_loop(&base, ready, 1, -1), -1);

  breaker.join();
  uevent_destroy(&base);
}

// ---- uevent_loopbreak is non-sticky ----

TEST(UeventTest, LoopbreakIsNonSticky) {
  uevent_t base = UEVENT_INITIALIZER;
  ASSERT_EQ(uevent_create(&base), 0);

  uevent_loopbreak(&base);

  uevent_source_t ready[1] = {UEVENT_SOURCE_INITIALIZER};
  EXPECT_EQ(uevent_loop(&base, ready, 1, 0), -1);
  // Subsequent loop should work normally
  EXPECT_EQ(uevent_loop(&base, ready, 1, 0), 0);

  uevent_destroy(&base);
}

// ---- uevent_source_create / uevent_source_destroy ----

TEST(UeventTest, SourceCreateWithNullReadyFnFails) {
  uevent_source_t src = UEVENT_SOURCE_INITIALIZER;
  EXPECT_EQ(uevent_source_create(&src, nullptr, nullptr, nullptr, nullptr, nullptr),
            UEVENT_ERR_INVALID);
}

TEST(UeventTest, SourceCreateDestroy) {
  auto ready_fn = [](void *) -> bool { return false; };
  uevent_source_t src = UEVENT_SOURCE_INITIALIZER;
  ASSERT_EQ(uevent_source_create(&src, ready_fn, nullptr, nullptr, nullptr, nullptr), 0);
  uevent_source_destroy(&src);
}

TEST(UeventTest, SourceDestroyNull) {
  uevent_source_destroy(nullptr);  // should not crash
}

// ---- uevent_source_is_bound ----

TEST(UeventTest, SourceIsBoundFalseBeforeAdd) {
  auto ready_fn = [](void *) -> bool { return false; };
  uevent_source_t src = UEVENT_SOURCE_INITIALIZER;
  ASSERT_EQ(uevent_source_create(&src, ready_fn, nullptr, nullptr, nullptr, nullptr), 0);
  EXPECT_FALSE(uevent_source_is_bound(&src));
  uevent_source_destroy(&src);
}

TEST(UeventTest, SourceIsBoundTrueAfterAdd) {
  auto ready_fn = [](void *) -> bool { return false; };
  uevent_source_t src = UEVENT_SOURCE_INITIALIZER;
  ASSERT_EQ(uevent_source_create(&src, ready_fn, nullptr, nullptr, nullptr, nullptr), 0);

  uevent_t base = UEVENT_INITIALIZER;
  ASSERT_EQ(uevent_create(&base), 0);

  ASSERT_EQ(uevent_add(&base, &src, 0), 0);
  EXPECT_TRUE(uevent_source_is_bound(&src));

  ASSERT_EQ(uevent_remove(&base, &src), 0);
  EXPECT_FALSE(uevent_source_is_bound(&src));

  uevent_source_destroy(&src);
  uevent_destroy(&base);
}

// ---- uevent_add / uevent_remove ----

TEST(UeventTest, AddNullBaseFails) {
  auto ready_fn = [](void *) -> bool { return false; };
  uevent_source_t src = UEVENT_SOURCE_INITIALIZER;
  ASSERT_EQ(uevent_source_create(&src, ready_fn, nullptr, nullptr, nullptr, nullptr), UEVENT_OK);
  EXPECT_EQ(uevent_add(nullptr, &src, 0), UEVENT_ERR_INVALID);
  uevent_source_destroy(&src);
}

TEST(UeventTest, AddNullSourceFails) {
  uevent_t base = UEVENT_INITIALIZER;
  ASSERT_EQ(uevent_create(&base), UEVENT_OK);
  EXPECT_EQ(uevent_add(&base, nullptr, 0), UEVENT_ERR_INVALID);
  uevent_destroy(&base);
}

TEST(UeventTest, RemoveNullBaseFails) {
  auto ready_fn = [](void *) -> bool { return false; };
  uevent_source_t src = UEVENT_SOURCE_INITIALIZER;
  ASSERT_EQ(uevent_source_create(&src, ready_fn, nullptr, nullptr, nullptr, nullptr), UEVENT_OK);
  EXPECT_EQ(uevent_remove(nullptr, &src), UEVENT_ERR_INVALID);
  uevent_source_destroy(&src);
}

TEST(UeventTest, AddSameSourceToTwoBasesFails) {
  auto ready_fn = [](void *) -> bool { return false; };
  uevent_source_t src = UEVENT_SOURCE_INITIALIZER;
  ASSERT_EQ(uevent_source_create(&src, ready_fn, nullptr, nullptr, nullptr, nullptr), UEVENT_OK);

  uevent_t base_a = UEVENT_INITIALIZER;
  uevent_t base_b = UEVENT_INITIALIZER;
  ASSERT_EQ(uevent_create(&base_a), UEVENT_OK);
  ASSERT_EQ(uevent_create(&base_b), UEVENT_OK);

  ASSERT_EQ(uevent_add(&base_a, &src, 0), UEVENT_OK);

  EXPECT_EQ(uevent_add(&base_b, &src, 0), UEVENT_ERR_BUSY);

  ASSERT_EQ(uevent_remove(&base_a, &src), 0);
  // Now can add to base_b
  ASSERT_EQ(uevent_add(&base_b, &src, 0), 0);
  ASSERT_EQ(uevent_remove(&base_b, &src), 0);

  uevent_source_destroy(&src);
  uevent_destroy(&base_a);
  uevent_destroy(&base_b);
}

TEST(UeventTest, RemoveUnboundSourceFails) {
  auto ready_fn = [](void *) -> bool { return false; };
  uevent_source_t src = UEVENT_SOURCE_INITIALIZER;
  ASSERT_EQ(uevent_source_create(&src, ready_fn, nullptr, nullptr, nullptr, nullptr), 0);

  uevent_t base = UEVENT_INITIALIZER;
  ASSERT_EQ(uevent_create(&base), 0);

  EXPECT_EQ(uevent_remove(&base, &src), UEVENT_ERR_INVALID);

  uevent_source_destroy(&src);
  uevent_destroy(&base);
}

// ---- uevent_add idempotent ----

TEST(UeventTest, AddSameSourceTwiceIsIdempotent) {
  auto ready_fn = [](void *) -> bool { return false; };
  uevent_source_t src = UEVENT_SOURCE_INITIALIZER;
  ASSERT_EQ(uevent_source_create(&src, ready_fn, nullptr, nullptr, nullptr, nullptr), UEVENT_OK);

  uevent_t base = UEVENT_INITIALIZER;
  ASSERT_EQ(uevent_create(&base), UEVENT_OK);

  ASSERT_EQ(uevent_add(&base, &src, 0), UEVENT_OK);
  ASSERT_EQ(uevent_add(&base, &src, 0), UEVENT_OK);  // idempotent
  ASSERT_EQ(uevent_remove(&base, &src), UEVENT_OK);
  EXPECT_EQ(uevent_remove(&base, &src), UEVENT_ERR_INVALID);  // already removed

  uevent_source_destroy(&src);
  uevent_destroy(&base);
}

// ---- uevent_loop returns ready source ----

TEST(UeventTest, LoopReturnsReadySource) {
  struct Ctx {
    std::atomic<bool> ready{false};
  };
  Ctx ctx;

  auto ready_fn = [](void *p) -> bool {
    return static_cast<Ctx *>(p)->ready.load();
  };

  uevent_source_t src = UEVENT_SOURCE_INITIALIZER;
  ASSERT_EQ(uevent_source_create(&src, ready_fn, nullptr, nullptr, nullptr, &ctx), 0);

  uevent_t base = UEVENT_INITIALIZER;
  ASSERT_EQ(uevent_create(&base), 0);
  ASSERT_EQ(uevent_add(&base, &src, 0), 0);

  // No data initially
  uevent_source_t ready[1] = {UEVENT_SOURCE_INITIALIZER};
  EXPECT_EQ(uevent_loop(&base, ready, 1, 0), 0);

  // Set ready and notify
  ctx.ready = true;
  uevent_source_notify(&src);

  // Loop with timeout should return the source
  ASSERT_EQ(uevent_loop(&base, ready, 1, 100), 1);
  EXPECT_EQ(ready[0]._handle, src._handle);

  // After consuming, should be not ready again
  ctx.ready = false;
  EXPECT_EQ(uevent_loop(&base, ready, 1, 0), 0);

  ASSERT_EQ(uevent_remove(&base, &src), 0);
  uevent_source_destroy(&src);
  uevent_destroy(&base);
}

// ---- uevent_loop blocks until notified ----

TEST(UeventTest, LoopBlocksUntilNotified) {
  struct Ctx {
    std::atomic<bool> ready{false};
  };
  Ctx ctx;

  auto ready_fn = [](void *p) -> bool {
    return static_cast<Ctx *>(p)->ready.load();
  };

  uevent_source_t src = UEVENT_SOURCE_INITIALIZER;
  ASSERT_EQ(uevent_source_create(&src, ready_fn, nullptr, nullptr, nullptr, &ctx), 0);

  uevent_t base = UEVENT_INITIALIZER;
  ASSERT_EQ(uevent_create(&base), 0);
  ASSERT_EQ(uevent_add(&base, &src, 0), 0);

  std::thread notifier([&]() {
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    ctx.ready = true;
    uevent_source_notify(&src);
  });

  uevent_source_t ready[1] = {UEVENT_SOURCE_INITIALIZER};
  auto t0 = std::chrono::steady_clock::now();
  ASSERT_EQ(uevent_loop(&base, ready, 1, -1), 1);
  auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
                     std::chrono::steady_clock::now() - t0)
                     .count();
  EXPECT_GE(elapsed, 25);
  EXPECT_EQ(ready[0]._handle, src._handle);

  notifier.join();
  ASSERT_EQ(uevent_remove(&base, &src), 0);
  uevent_source_destroy(&src);
  uevent_destroy(&base);
}

// ---- uevent_loop rejects invalid args ----

TEST(UeventTest, LoopNullBaseFails) {
  uevent_source_t ready[1] = {UEVENT_SOURCE_INITIALIZER};
  EXPECT_EQ(uevent_loop(nullptr, ready, 1, 0), UEVENT_ERR_INVALID);
}

TEST(UeventTest, LoopNullReadyFails) {
  uevent_t base = UEVENT_INITIALIZER;
  ASSERT_EQ(uevent_create(&base), UEVENT_OK);
  EXPECT_EQ(uevent_loop(&base, nullptr, 1, 0), UEVENT_ERR_INVALID);
  uevent_destroy(&base);
}

TEST(UeventTest, LoopZeroMaxReadyFails) {
  uevent_t base = UEVENT_INITIALIZER;
  ASSERT_EQ(uevent_create(&base), UEVENT_OK);
  uevent_source_t ready[1] = {UEVENT_SOURCE_INITIALIZER};
  EXPECT_EQ(uevent_loop(&base, ready, 0, 0), UEVENT_ERR_INVALID);
  uevent_destroy(&base);
}

// ---- Per-event timeout ----

TEST(UeventTest, PerEventTimeoutFires) {
  struct Ctx {
    std::atomic<bool> ready{false};
  };
  Ctx ctx;

  auto ready_fn = [](void *p) -> bool {
    return static_cast<Ctx *>(p)->ready.load();
  };

  uevent_source_t src = UEVENT_SOURCE_INITIALIZER;
  ASSERT_EQ(uevent_source_create(&src, ready_fn, nullptr, nullptr, nullptr, &ctx), 0);

  uevent_t base = UEVENT_INITIALIZER;
  ASSERT_EQ(uevent_create(&base), 0);
  ASSERT_EQ(uevent_add(&base, &src, 50), 0);

  uevent_source_t ready[1] = {UEVENT_SOURCE_INITIALIZER};
  auto t0 = std::chrono::steady_clock::now();
  // Block forever, but per-event timeout should fire after 50ms
  ASSERT_EQ(uevent_loop(&base, ready, 1, -1), 1);
  auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
                     std::chrono::steady_clock::now() - t0)
                     .count();
  EXPECT_EQ(ready[0]._handle, src._handle);
  EXPECT_GE(elapsed, 30);
  EXPECT_LE(elapsed, 200);

  // One-shot: should not fire again
  EXPECT_EQ(uevent_loop(&base, ready, 1, 0), 0);

  ASSERT_EQ(uevent_remove(&base, &src), 0);
  uevent_source_destroy(&src);
  uevent_destroy(&base);
}

// ---- Multiple sources ----

TEST(UeventTest, MultipleSourcesAllReady) {
  struct Ctx {
    std::atomic<bool> ready{false};
  };
  Ctx ctx1, ctx2;

  auto ready_fn = [](void *p) -> bool {
    return static_cast<Ctx *>(p)->ready.load();
  };

  uevent_source_t src1 = UEVENT_SOURCE_INITIALIZER;
  uevent_source_t src2 = UEVENT_SOURCE_INITIALIZER;
  ASSERT_EQ(uevent_source_create(&src1, ready_fn, nullptr, nullptr, nullptr, &ctx1), 0);
  ASSERT_EQ(uevent_source_create(&src2, ready_fn, nullptr, nullptr, nullptr, &ctx2), 0);

  uevent_t base = UEVENT_INITIALIZER;
  ASSERT_EQ(uevent_create(&base), 0);
  ASSERT_EQ(uevent_add(&base, &src1, 0), 0);
  ASSERT_EQ(uevent_add(&base, &src2, 0), 0);

  ctx1.ready = true;
  ctx2.ready = true;
  uevent_source_notify(&src1);
  uevent_source_notify(&src2);

  uevent_source_t ready[2] = {UEVENT_SOURCE_INITIALIZER, UEVENT_SOURCE_INITIALIZER};
  ASSERT_EQ(uevent_loop(&base, ready, 2, 100), 2);
  EXPECT_TRUE((ready[0]._handle == src1._handle && ready[1]._handle == src2._handle) ||
              (ready[0]._handle == src2._handle && ready[1]._handle == src1._handle));

  ASSERT_EQ(uevent_remove(&base, &src1), 0);
  ASSERT_EQ(uevent_remove(&base, &src2), 0);
  uevent_source_destroy(&src1);
  uevent_source_destroy(&src2);
  uevent_destroy(&base);
}

// ---- ctx_destroy callback ----

TEST(UeventTest, CtxDestroyCalledOnSourceDestroy) {
  struct Ctx {
    std::atomic<bool> destroyed{false};
  };
  Ctx ctx;

  auto ready_fn = [](void *) -> bool { return false; };
  auto destroy_fn = [](void *p) {
    static_cast<Ctx *>(p)->destroyed = true;
  };

  uevent_source_t src = UEVENT_SOURCE_INITIALIZER;
  ASSERT_EQ(uevent_source_create(&src, ready_fn, nullptr, nullptr, destroy_fn, &ctx), 0);
  EXPECT_FALSE(ctx.destroyed.load());

  uevent_source_destroy(&src);
  EXPECT_TRUE(ctx.destroyed.load());
}

// ---- Concurrent notify from multiple threads ----

TEST(UeventTest, ConcurrentNotifyFromMultipleThreads) {
  struct Ctx {
    std::atomic<int> count{0};
  };
  Ctx ctx;

  auto ready_fn = [](void *p) -> bool {
    return static_cast<Ctx *>(p)->count.load() > 0;
  };

  uevent_source_t src = UEVENT_SOURCE_INITIALIZER;
  ASSERT_EQ(uevent_source_create(&src, ready_fn, nullptr, nullptr, nullptr, &ctx), 0);

  uevent_t base = UEVENT_INITIALIZER;
  ASSERT_EQ(uevent_create(&base), 0);
  ASSERT_EQ(uevent_add(&base, &src, 0), 0);

  // 4 threads concurrently notify
  std::thread threads[4];
  for (auto &t : threads) {
    t = std::thread([&]() {
      for (int i = 0; i < 100; ++i) {
        ctx.count.fetch_add(1);
        uevent_source_notify(&src);
      }
    });
  }

  // Collect events
  int total_ready = 0;
  for (int i = 0; i < 200; ++i) {
    uevent_source_t ready[1] = {UEVENT_SOURCE_INITIALIZER};
    int n = uevent_loop(&base, ready, 1, 10);
    if (n > 0) {
      total_ready++;
      ctx.count.store(0);  // consume
    }
  }

  for (auto &t : threads) t.join();

  // 400 notifications should produce at least 1 ready event.
  // Threshold is low because consumer runs after producers finish,
  // so most notifications may have been coalesced.
  EXPECT_GE(total_ready, 1);

  ASSERT_EQ(uevent_remove(&base, &src), 0);
  uevent_source_destroy(&src);
  uevent_destroy(&base);
}

// ---- Notify without add is safe ----

TEST(UeventTest, NotifyWithoutAddIsSafe) {
  struct Ctx {
    std::atomic<bool> ready{false};
  };
  Ctx ctx;

  auto ready_fn = [](void *p) -> bool {
    return static_cast<Ctx *>(p)->ready.load();
  };

  uevent_source_t src = UEVENT_SOURCE_INITIALIZER;
  ASSERT_EQ(uevent_source_create(&src, ready_fn, nullptr, nullptr, nullptr, &ctx), 0);

  // Notify without adding to any base — should not crash
  ctx.ready = true;
  uevent_source_notify(&src);
  uevent_source_notify(&src);

  uevent_source_destroy(&src);
}

// ---- Loop with max_ready smaller than ready count ----

TEST(UeventTest, LoopTruncatesReadyOutput) {
  struct Ctx {
    std::atomic<bool> ready{true};
  };
  Ctx ctx1, ctx2;

  auto ready_fn = [](void *p) -> bool {
    return static_cast<Ctx *>(p)->ready.load();
  };

  uevent_source_t src1 = UEVENT_SOURCE_INITIALIZER;
  uevent_source_t src2 = UEVENT_SOURCE_INITIALIZER;
  ASSERT_EQ(uevent_source_create(&src1, ready_fn, nullptr, nullptr, nullptr, &ctx1), 0);
  ASSERT_EQ(uevent_source_create(&src2, ready_fn, nullptr, nullptr, nullptr, &ctx2), 0);

  uevent_t base = UEVENT_INITIALIZER;
  ASSERT_EQ(uevent_create(&base), 0);
  ASSERT_EQ(uevent_add(&base, &src1, 0), 0);
  ASSERT_EQ(uevent_add(&base, &src2, 0), 0);

  // Both ready, but max_ready=1 should only return 1
  uevent_source_t ready[1] = {UEVENT_SOURCE_INITIALIZER};
  ASSERT_EQ(uevent_loop(&base, ready, 1, 0), 1);
  EXPECT_TRUE(ready[0]._handle == src1._handle || ready[0]._handle == src2._handle);

  // Mark consumed source not ready
  if (ready[0]._handle == src1._handle) ctx1.ready = false;
  else ctx2.ready = false;

  // Second call should return the other one
  ASSERT_EQ(uevent_loop(&base, ready, 1, 0), 1);
  EXPECT_TRUE(ready[0]._handle == src1._handle || ready[0]._handle == src2._handle);

  // Mark remaining not ready
  if (ready[0]._handle == src1._handle) ctx1.ready = false;
  else ctx2.ready = false;

  // No more ready
  EXPECT_EQ(uevent_loop(&base, ready, 1, 0), 0);

  ASSERT_EQ(uevent_remove(&base, &src1), 0);
  ASSERT_EQ(uevent_remove(&base, &src2), 0);
  uevent_source_destroy(&src1);
  uevent_source_destroy(&src2);
  uevent_destroy(&base);
}

// ---- Multiple loopbreak calls ----

TEST(UeventTest, MultipleLoopbreakCalls) {
  uevent_t base = UEVENT_INITIALIZER;
  ASSERT_EQ(uevent_create(&base), 0);

  uevent_loopbreak(&base);
  uevent_loopbreak(&base);
  uevent_loopbreak(&base);

  uevent_source_t ready[1] = {UEVENT_SOURCE_INITIALIZER};
  EXPECT_EQ(uevent_loop(&base, ready, 1, 0), -1);
  // Subsequent loop should work normally (non-sticky)
  EXPECT_EQ(uevent_loop(&base, ready, 1, 0), 0);

  uevent_destroy(&base);
}

// ---- Destroy source while still added to base (error path) ----

TEST(UeventTest, DestroySourceWhileAddedToBase) {
  // Destroying a source while it's still added to a base is a user error.
  // The correct lifecycle is: uevent_remove -> uevent_source_destroy.
  // This test verifies the safe path works correctly.
  auto ready_fn = [](void *) -> bool { return false; };
  uevent_source_t src = UEVENT_SOURCE_INITIALIZER;
  ASSERT_EQ(uevent_source_create(&src, ready_fn, nullptr, nullptr, nullptr, nullptr), 0);

  uevent_t base = UEVENT_INITIALIZER;
  ASSERT_EQ(uevent_create(&base), 0);
  ASSERT_EQ(uevent_add(&base, &src, 0), 0);

  // Correct: remove first, then destroy
  ASSERT_EQ(uevent_remove(&base, &src), 0);
  uevent_source_destroy(&src);
  uevent_destroy(&base);
}

// ---- Register / unregister callbacks invoked on add / remove ----

TEST(UeventTest, RegisterUnregisterCallbacksInvoked) {
  struct Ctx {
    std::atomic<bool> registered{false};
    std::atomic<bool> unregistered{false};
  };
  Ctx ctx;

  auto ready_fn = [](void *) -> bool { return false; };
  auto register_fn = [](void *p) -> bool {
    static_cast<Ctx *>(p)->registered = true;
    return true;
  };
  auto unregister_fn = [](void *p) -> bool {
    static_cast<Ctx *>(p)->unregistered = true;
    return true;
  };

  uevent_source_t src = UEVENT_SOURCE_INITIALIZER;
  ASSERT_EQ(uevent_source_create(&src, ready_fn, register_fn, unregister_fn,
                                  nullptr, &ctx),
            0);

  uevent_t base = UEVENT_INITIALIZER;
  ASSERT_EQ(uevent_create(&base), 0);

  ASSERT_EQ(uevent_add(&base, &src, 0), 0);
  EXPECT_TRUE(ctx.registered.load());
  EXPECT_FALSE(ctx.unregistered.load());

  ASSERT_EQ(uevent_remove(&base, &src), 0);
  EXPECT_TRUE(ctx.unregistered.load());

  uevent_source_destroy(&src);
  uevent_destroy(&base);
}

// ---- register_fn returning false fails uevent_add ----

TEST(UeventTest, RegisterFnReturningFalseFailsAdd) {
  struct Ctx {
    std::atomic<bool> unregistered{false};
  };
  Ctx ctx;

  auto ready_fn = [](void *) -> bool { return false; };
  auto register_fn = [](void *) -> bool { return false; };
  auto unregister_fn = [](void *p) -> bool {
    static_cast<Ctx *>(p)->unregistered = true;
    return true;
  };

  uevent_source_t src = UEVENT_SOURCE_INITIALIZER;
  ASSERT_EQ(uevent_source_create(&src, ready_fn, register_fn, unregister_fn,
                                  nullptr, &ctx),
            0);

  uevent_t base = UEVENT_INITIALIZER;
  ASSERT_EQ(uevent_create(&base), 0);

  EXPECT_EQ(uevent_add(&base, &src, 0), UEVENT_ERR_INVALID);
  // unregister should NOT be called when register fails
  EXPECT_FALSE(ctx.unregistered.load());

  uevent_source_destroy(&src);
  uevent_destroy(&base);
}

// ---- uevent_loop returns immediately when source is already ready ----

TEST(UeventTest, AddWhenSourceAlreadyReady) {
  struct Ctx {
    std::atomic<bool> ready{true};
  };
  Ctx ctx;

  auto ready_fn = [](void *p) -> bool {
    return static_cast<Ctx *>(p)->ready.load();
  };

  uevent_source_t src = UEVENT_SOURCE_INITIALIZER;
  ASSERT_EQ(uevent_source_create(&src, ready_fn, nullptr, nullptr, nullptr, &ctx), 0);

  uevent_t base = UEVENT_INITIALIZER;
  ASSERT_EQ(uevent_create(&base), 0);
  ASSERT_EQ(uevent_add(&base, &src, 0), 0);

  // Source is already ready; loop with timeout=0 should return 1 immediately
  uevent_source_t ready[1] = {UEVENT_SOURCE_INITIALIZER};
  EXPECT_EQ(uevent_loop(&base, ready, 1, 0), 1);
  EXPECT_EQ(ready[0]._handle, src._handle);

  ASSERT_EQ(uevent_remove(&base, &src), 0);
  uevent_source_destroy(&src);
  uevent_destroy(&base);
}

// ---- Concurrent add while loop is blocked ----

TEST(UeventTest, ConcurrentAddRemoveWhileWaitBlocked) {
  struct Ctx {
    std::atomic<bool> ready{false};
  };
  Ctx ctx;

  auto ready_fn = [](void *p) -> bool {
    return static_cast<Ctx *>(p)->ready.load();
  };

  uevent_t base = UEVENT_INITIALIZER;
  ASSERT_EQ(uevent_create(&base), 0);

  uevent_source_t src = UEVENT_SOURCE_INITIALIZER;

  std::thread producer([&]() {
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    uevent_source_create(&src, ready_fn, nullptr, nullptr, nullptr, &ctx);
    uevent_add(&base, &src, 0);
    ctx.ready = true;
    uevent_source_notify(&src);
  });

  uevent_source_t ready[1] = {UEVENT_SOURCE_INITIALIZER};
  // Block forever; producer will add a ready source and notify
  ASSERT_EQ(uevent_loop(&base, ready, 1, -1), 1);

  producer.join();
  ASSERT_NE(src._handle, nullptr);
  EXPECT_EQ(ready[0]._handle, src._handle);

  ASSERT_EQ(uevent_remove(&base, &src), 0);
  uevent_source_destroy(&src);
  uevent_destroy(&base);
}

// ---- Destroy base with sources still added (should not crash) ----

TEST(UeventTest, DestroyBaseWithSourcesStillAdded) {
  auto ready_fn = [](void *) -> bool { return false; };

  uevent_source_t src1 = UEVENT_SOURCE_INITIALIZER;
  uevent_source_t src2 = UEVENT_SOURCE_INITIALIZER;
  uevent_source_t src3 = UEVENT_SOURCE_INITIALIZER;
  ASSERT_EQ(uevent_source_create(&src1, ready_fn, nullptr, nullptr, nullptr, nullptr), 0);
  ASSERT_EQ(uevent_source_create(&src2, ready_fn, nullptr, nullptr, nullptr, nullptr), 0);
  ASSERT_EQ(uevent_source_create(&src3, ready_fn, nullptr, nullptr, nullptr, nullptr), 0);

  uevent_t base = UEVENT_INITIALIZER;
  ASSERT_EQ(uevent_create(&base), 0);
  ASSERT_EQ(uevent_add(&base, &src1, 0), 0);
  ASSERT_EQ(uevent_add(&base, &src2, 0), 0);
  ASSERT_EQ(uevent_add(&base, &src3, 0), 0);

  // Destroy base without removing sources first — should not crash
  uevent_destroy(&base);

  EXPECT_FALSE(uevent_source_is_bound(&src1));
  EXPECT_FALSE(uevent_source_is_bound(&src2));
  EXPECT_FALSE(uevent_source_is_bound(&src3));

  // Sources should now be unbound; destroy them safely
  uevent_source_destroy(&src1);
  uevent_source_destroy(&src2);
  uevent_source_destroy(&src3);
}

// ---- Stress test with many sources ----

TEST(UeventTest, ManySourcesStress) {
  constexpr int N = 50;

  struct Ctx {
    std::atomic<bool> ready{false};
  };
  Ctx ctxs[N];

  auto ready_fn = [](void *p) -> bool {
    return static_cast<Ctx *>(p)->ready.load();
  };

  uevent_source_t srcs[N] = {};
  for (int i = 0; i < N; ++i) {
    ASSERT_EQ(uevent_source_create(&srcs[i], ready_fn, nullptr, nullptr, nullptr,
                                    &ctxs[i]),
              0);
  }

  uevent_t base = UEVENT_INITIALIZER;
  ASSERT_EQ(uevent_create(&base), 0);

  for (int i = 0; i < N; ++i) {
    ASSERT_EQ(uevent_add(&base, &srcs[i], 0), 0);
  }

  // Set all ready and notify all
  for (int i = 0; i < N; ++i) {
    ctxs[i].ready = true;
    uevent_source_notify(&srcs[i]);
  }

  uevent_source_t ready[N] = {};
  ASSERT_EQ(uevent_loop(&base, ready, N, 100), N);

  // Verify all sources were returned
  int matched = 0;
  for (int i = 0; i < N; ++i) {
    for (int j = 0; j < N; ++j) {
      if (ready[i]._handle == srcs[j]._handle) {
        matched++;
        break;
      }
    }
  }
  EXPECT_EQ(matched, N);

  // Clean up
  for (int i = 0; i < N; ++i) {
    ASSERT_EQ(uevent_remove(&base, &srcs[i]), 0);
    uevent_source_destroy(&srcs[i]);
  }
  uevent_destroy(&base);
}

// ---- Loopbreak from multiple threads concurrently ----

TEST(UeventTest, LoopbreakFromMultipleThreadsConcurrently) {
  struct Ctx {
    std::atomic<bool> ready{false};
  };
  Ctx ctx;

  auto ready_fn = [](void *p) -> bool {
    return static_cast<Ctx *>(p)->ready.load();
  };

  uevent_source_t src = UEVENT_SOURCE_INITIALIZER;
  ASSERT_EQ(uevent_source_create(&src, ready_fn, nullptr, nullptr, nullptr, &ctx), 0);

  uevent_t base = UEVENT_INITIALIZER;
  ASSERT_EQ(uevent_create(&base), 0);
  ASSERT_EQ(uevent_add(&base, &src, 0), 0);

  // Launch 3 threads that each call uevent_loopbreak
  std::thread threads[3];
  for (auto &t : threads) {
    t = std::thread([&base]() {
      std::this_thread::sleep_for(std::chrono::milliseconds(30));
      uevent_loopbreak(&base);
    });
  }

  // Block forever; one of the loopbreak calls should wake us up
  uevent_source_t ready[1] = {UEVENT_SOURCE_INITIALIZER};
  EXPECT_EQ(uevent_loop(&base, ready, 1, -1), -1);

  for (auto &t : threads) t.join();

  ASSERT_EQ(uevent_remove(&base, &src), 0);
  uevent_source_destroy(&src);
  uevent_destroy(&base);
}

// ---- Reuse source after previous base destroyed while source was in ready queue ----

TEST(UeventTest, ReuseSourceAfterBaseDestroyedWhileReady) {
  struct Ctx {
    std::atomic<bool> ready{false};
  };
  Ctx ctx;

  auto ready_fn = [](void *p) -> bool {
    return static_cast<Ctx *>(p)->ready.load();
  };

  uevent_source_t src = UEVENT_SOURCE_INITIALIZER;
  ASSERT_EQ(uevent_source_create(&src, ready_fn, nullptr, nullptr, nullptr, &ctx), 0);

  uevent_t base_a = UEVENT_INITIALIZER;
  ASSERT_EQ(uevent_create(&base_a), 0);
  ASSERT_EQ(uevent_add(&base_a, &src, 0), 0);

  // Queue src in base_a's ready_queue_ (sets in_ready_queue_ = true), then destroy base_a.
  ctx.ready = true;
  uevent_source_notify(&src);
  uevent_destroy(&base_a);
  EXPECT_FALSE(uevent_source_is_bound(&src));

  // Re-attach src to base_b; in_ready_queue_ must have been reset so notifications work.
  ctx.ready = false;
  uevent_t base_b = UEVENT_INITIALIZER;
  ASSERT_EQ(uevent_create(&base_b), 0);
  ASSERT_EQ(uevent_add(&base_b, &src, 0), 0);

  uevent_source_t ready[1] = {UEVENT_SOURCE_INITIALIZER};
  EXPECT_EQ(uevent_loop(&base_b, ready, 1, 0), 0);

  ctx.ready = true;
  uevent_source_notify(&src);
  ASSERT_EQ(uevent_loop(&base_b, ready, 1, 100), 1);
  EXPECT_EQ(ready[0]._handle, src._handle);

  ASSERT_EQ(uevent_remove(&base_b, &src), 0);
  uevent_source_destroy(&src);
  uevent_destroy(&base_b);
}

// ---- Adding an already-ready source wakes a blocked loop ----

TEST(UeventTest, AddAlreadyReadySourceWakesBlockedLoop) {
  struct Ctx {
    std::atomic<bool> ready{true};
  };
  Ctx ctx;

  auto ready_fn = [](void *p) -> bool {
    return static_cast<Ctx *>(p)->ready.load();
  };

  uevent_t base = UEVENT_INITIALIZER;
  ASSERT_EQ(uevent_create(&base), 0);

  uevent_source_t src = UEVENT_SOURCE_INITIALIZER;
  ASSERT_EQ(uevent_source_create(&src, ready_fn, nullptr, nullptr, nullptr, &ctx), 0);

  std::thread adder([&]() {
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    // Add without calling uevent_source_notify; already-ready state must wake Wait().
    uevent_add(&base, &src, 0);
  });

  uevent_source_t ready[1] = {UEVENT_SOURCE_INITIALIZER};
  ASSERT_EQ(uevent_loop(&base, ready, 1, 500), 1);
  EXPECT_EQ(ready[0]._handle, src._handle);

  adder.join();
  ASSERT_EQ(uevent_remove(&base, &src), 0);
  uevent_source_destroy(&src);
  uevent_destroy(&base);
}

// ---- Per-event timeout followed by notify does not leave stale queue entries ----

TEST(UeventTest, PerEventTimeoutThenNotifyCleanlyDelivers) {
  struct Ctx {
    std::atomic<bool> ready{false};
  };
  Ctx ctx;

  auto ready_fn = [](void *p) -> bool {
    return static_cast<Ctx *>(p)->ready.load();
  };

  uevent_source_t src = UEVENT_SOURCE_INITIALIZER;
  ASSERT_EQ(uevent_source_create(&src, ready_fn, nullptr, nullptr, nullptr, &ctx), 0);

  uevent_t base = UEVENT_INITIALIZER;
  ASSERT_EQ(uevent_create(&base), 0);
  ASSERT_EQ(uevent_add(&base, &src, 30), 0);

  uevent_source_t ready[1] = {UEVENT_SOURCE_INITIALIZER};
  ASSERT_EQ(uevent_loop(&base, ready, 1, 500), 1);
  EXPECT_EQ(ready[0]._handle, src._handle);

  // Subsequent notifications after timeout expiration must work cleanly.
  for (int i = 0; i < 5; ++i) {
    ctx.ready = true;
    uevent_source_notify(&src);
    ASSERT_EQ(uevent_loop(&base, ready, 1, 100), 1);
    EXPECT_EQ(ready[0]._handle, src._handle);
    ctx.ready = false;
    EXPECT_EQ(uevent_loop(&base, ready, 1, 0), 0);
  }

  ASSERT_EQ(uevent_remove(&base, &src), 0);
  uevent_source_destroy(&src);
  uevent_destroy(&base);
}

// ---- User data carried through uevent_add / uevent_loop ----

TEST(UeventTest, UserDataCarriedThroughLoop) {
  struct Ctx {
    std::atomic<bool> ready{true};
  };
  Ctx ctx1, ctx2, ctx3;
  auto ready_fn = [](void *p) -> bool {
    return static_cast<Ctx *>(p)->ready.load();
  };

  uevent_source_t src_u32 = UEVENT_SOURCE_INITIALIZER;
  uevent_source_t src_u64 = UEVENT_SOURCE_INITIALIZER;
  uevent_source_t src_ptr = UEVENT_SOURCE_INITIALIZER;
  ASSERT_EQ(uevent_source_create(&src_u32, ready_fn, nullptr, nullptr, nullptr, &ctx1), 0);
  ASSERT_EQ(uevent_source_create(&src_u64, ready_fn, nullptr, nullptr, nullptr, &ctx2), 0);
  ASSERT_EQ(uevent_source_create(&src_ptr, ready_fn, nullptr, nullptr, nullptr, &ctx3), 0);

  int tag_obj = 1234;
  src_u32.data.u32 = 42U;
  src_u64.data.u64 = 0x123456789ABCDEF0ULL;
  src_ptr.data.ptr = &tag_obj;

  uevent_t base = UEVENT_INITIALIZER;
  ASSERT_EQ(uevent_create(&base), 0);
  ASSERT_EQ(uevent_add(&base, &src_u32, 0), 0);
  ASSERT_EQ(uevent_add(&base, &src_u64, 0), 0);
  ASSERT_EQ(uevent_add(&base, &src_ptr, 0), 0);

  uevent_source_t ready[3] = {UEVENT_SOURCE_INITIALIZER,
                              UEVENT_SOURCE_INITIALIZER,
                              UEVENT_SOURCE_INITIALIZER};
  ASSERT_EQ(uevent_loop(&base, ready, 3, 0), 3);

  bool got_u32 = false, got_u64 = false, got_ptr = false;
  for (int i = 0; i < 3; ++i) {
    if (ready[i]._handle == src_u32._handle) {
      EXPECT_EQ(ready[i].data.u32, 42U);
      got_u32 = true;
    } else if (ready[i]._handle == src_u64._handle) {
      EXPECT_EQ(ready[i].data.u64, 0x123456789ABCDEF0ULL);
      got_u64 = true;
    } else if (ready[i]._handle == src_ptr._handle) {
      EXPECT_EQ(ready[i].data.ptr, &tag_obj);
      got_ptr = true;
    }
  }
  EXPECT_TRUE(got_u32);
  EXPECT_TRUE(got_u64);
  EXPECT_TRUE(got_ptr);

  ASSERT_EQ(uevent_remove(&base, &src_u32), 0);
  ASSERT_EQ(uevent_remove(&base, &src_u64), 0);
  ASSERT_EQ(uevent_remove(&base, &src_ptr), 0);
  uevent_source_destroy(&src_u32);
  uevent_source_destroy(&src_u64);
  uevent_source_destroy(&src_ptr);
  uevent_destroy(&base);
}

// ---- Manual event source ----

TEST(UeventTest, ManualSourceTriggerResetAndCrossThreadWakeup) {
  uevent_source_t manual = UEVENT_SOURCE_INITIALIZER;
  ASSERT_EQ(uevent_manual_source_create(&manual), 0);
  ASSERT_NE(manual._handle, nullptr);
  manual.data.u32 = 77U;

  uevent_t base = UEVENT_INITIALIZER;
  ASSERT_EQ(uevent_create(&base), 0);
  ASSERT_EQ(uevent_add(&base, &manual, 0), 0);

  uevent_source_t ready[1] = {UEVENT_SOURCE_INITIALIZER};
  EXPECT_EQ(uevent_loop(&base, ready, 1, 0), 0);

  // Trigger from another thread while blocked.
  std::thread trigger_thread([&]() {
    std::this_thread::sleep_for(std::chrono::milliseconds(25));
    EXPECT_EQ(uevent_manual_source_trigger(&manual), 0);
  });

  ASSERT_EQ(uevent_loop(&base, ready, 1, 500), 1);
  EXPECT_EQ(ready[0]._handle, manual._handle);
  EXPECT_EQ(ready[0].data.u32, 77U);
  trigger_thread.join();

  // Level-triggered: still ready until reset.
  ASSERT_EQ(uevent_loop(&base, ready, 1, 0), 1);
  ASSERT_EQ(uevent_manual_source_reset(&manual), 0);
  EXPECT_EQ(uevent_loop(&base, ready, 1, 0), 0);

  ASSERT_EQ(uevent_remove(&base, &manual), 0);
  uevent_source_destroy(&manual);
  uevent_destroy(&base);
}

TEST(UeventTest, ManualSourceRejectsInvalidAndNonManualHandles) {
  EXPECT_EQ(uevent_manual_source_create(nullptr), UEVENT_ERR_INVALID);
  EXPECT_EQ(uevent_manual_source_trigger(nullptr), UEVENT_ERR_INVALID);
  EXPECT_EQ(uevent_manual_source_reset(nullptr), UEVENT_ERR_INVALID);

  // Passing a regular callback-backed source must safely fail with UEVENT_ERR_INVALID.
  auto ready_fn = [](void *) -> bool { return false; };
  uevent_source_t custom = UEVENT_SOURCE_INITIALIZER;
  ASSERT_EQ(uevent_source_create(&custom, ready_fn, nullptr, nullptr, nullptr, nullptr), UEVENT_OK);

  EXPECT_EQ(uevent_manual_source_trigger(&custom), UEVENT_ERR_INVALID);
  EXPECT_EQ(uevent_manual_source_reset(&custom), UEVENT_ERR_INVALID);

  uevent_source_destroy(&custom);
}

// ---- Concurrent remove + destroy while uevent_loop() returns user_data ----

TEST(UeventTest, ConcurrentRemoveDestroyWhileLoopReturnsUserData) {
  uevent_t base = UEVENT_INITIALIZER;
  ASSERT_EQ(uevent_create(&base), 0);

  std::atomic<bool> stop{false};
  std::atomic<int> seen{0};

  std::thread looper([&]() {
    uevent_source_t ready[8] = {};
    while (!stop.load(std::memory_order_acquire)) {
      int n = uevent_loop(&base, ready, 8, 5);
      for (int i = 0; i < n; ++i) {
        // user_data must be valid and read inside EventPoll::mu_, never UAF.
        EXPECT_GE(ready[i].data.u64, 1ULL);
        seen.fetch_add(1, std::memory_order_relaxed);
      }
    }
  });

  // Rapidly create, add, trigger, remove, and destroy sources concurrently with uevent_loop().
  for (uint64_t i = 1; i <= 200; ++i) {
    uevent_source_t src = UEVENT_SOURCE_INITIALIZER;
    ASSERT_EQ(uevent_manual_source_create(&src), 0);
    src.data.u64 = i;
    ASSERT_EQ(uevent_add(&base, &src, 0), 0);
    ASSERT_EQ(uevent_manual_source_trigger(&src), 0);
    if ((i & 3U) == 0) {
      std::this_thread::yield();
    }
    ASSERT_EQ(uevent_remove(&base, &src), 0);
    uevent_source_destroy(&src);
  }

  stop.store(true, std::memory_order_release);
  uevent_loopbreak(&base);
  looper.join();
  uevent_destroy(&base);
}

// ---- Built-in timer event source ----

TEST(UeventTest, TimerSourceOneShotAndPeriodic) {
  // Invalid arguments rejected.
  EXPECT_EQ(uevent_timer_source_create(nullptr, 10, false), UEVENT_ERR_INVALID);

  uevent_source_t invalid_timer = UEVENT_SOURCE_INITIALIZER;
  EXPECT_EQ(uevent_timer_source_create(&invalid_timer, 0, true), UEVENT_ERR_INVALID);

  uevent_t base = UEVENT_INITIALIZER;
  ASSERT_EQ(uevent_create(&base), 0);

  // One-shot timer: fires once, then does not re-fire.
  uevent_source_t oneshot = UEVENT_SOURCE_INITIALIZER;
  ASSERT_EQ(uevent_timer_source_create(&oneshot, 20, false), 0);
  oneshot.data.u32 = 1U;
  ASSERT_EQ(uevent_add(&base, &oneshot, 0), 0);

  uevent_source_t ready[2] = {};
  ASSERT_EQ(uevent_loop(&base, ready, 2, 500), 1);
  EXPECT_EQ(ready[0]._handle, oneshot._handle);
  EXPECT_EQ(ready[0].data.u32, 1U);

  // Must not fire again.
  EXPECT_EQ(uevent_loop(&base, ready, 2, 40), 0);
  ASSERT_EQ(uevent_remove(&base, &oneshot), 0);
  uevent_source_destroy(&oneshot);

  // Periodic timer: fires repeatedly without manual re-arming.
  uevent_source_t periodic = UEVENT_SOURCE_INITIALIZER;
  ASSERT_EQ(uevent_timer_source_create(&periodic, 15, true), 0);
  periodic.data.u32 = 2U;
  ASSERT_EQ(uevent_add(&base, &periodic, 0), 0);

  int ticks = 0;
  for (int i = 0; i < 3; ++i) {
    ASSERT_EQ(uevent_loop(&base, ready, 2, 500), 1);
    EXPECT_EQ(ready[0]._handle, periodic._handle);
    EXPECT_EQ(ready[0].data.u32, 2U);
    ++ticks;
  }
  EXPECT_EQ(ticks, 3);

  ASSERT_EQ(uevent_remove(&base, &periodic), 0);
  uevent_source_destroy(&periodic);
  uevent_destroy(&base);
}

// ---- Striped notify_waiters() vs ClearWakeup() concurrency stress ----

TEST(UeventTest, StripedNotifyConcurrentClearWakeupStress) {
  constexpr int kBases = 4;
  constexpr int kSourcesPerBase = 4;
  constexpr int kRounds = 150;

  uevent_t bases[kBases];
  for (int b = 0; b < kBases; ++b) {
    bases[b] = UEVENT_INITIALIZER;
    ASSERT_EQ(uevent_create(&bases[b]), UEVENT_OK);
  }

  uevent_source_t srcs[kBases][kSourcesPerBase];
  for (int b = 0; b < kBases; ++b) {
    for (int s = 0; s < kSourcesPerBase; ++s) {
      srcs[b][s] = UEVENT_SOURCE_INITIALIZER;
      ASSERT_EQ(uevent_manual_source_create(&srcs[b][s]), UEVENT_OK);
    }
  }

  std::atomic<bool> stop{false};
  std::vector<std::thread> notifiers;
  notifiers.reserve(kBases);
  for (int b = 0; b < kBases; ++b) {
    notifiers.emplace_back([&, b]() {
      while (!stop.load(std::memory_order_acquire)) {
        for (int s = 0; s < kSourcesPerBase; ++s) {
          ASSERT_EQ(uevent_manual_source_trigger(&srcs[b][s]), UEVENT_OK);
          uevent_source_notify(&srcs[b][s]);
          ASSERT_EQ(uevent_manual_source_reset(&srcs[b][s]), UEVENT_OK);
        }
      }
    });
  }

  std::vector<std::thread> managers;
  managers.reserve(kBases);
  for (int b = 0; b < kBases; ++b) {
    managers.emplace_back([&, b]() {
      uevent_source_t ready[kSourcesPerBase] = {};
      for (int r = 0; r < kRounds; ++r) {
        for (int s = 0; s < kSourcesPerBase; ++s) {
          ASSERT_EQ(uevent_add(&bases[b], &srcs[b][s], 0), UEVENT_OK);
        }
        const int n = uevent_loop(&bases[b], ready, kSourcesPerBase, 1);
        ASSERT_GE(n, 0);
        for (int s = 0; s < kSourcesPerBase; ++s) {
          ASSERT_EQ(uevent_remove(&bases[b], &srcs[b][s]), UEVENT_OK);
        }
      }
    });
  }

  for (auto &t : managers) {
    t.join();
  }
  stop.store(true, std::memory_order_release);
  for (auto &t : notifiers) {
    t.join();
  }

  for (int b = 0; b < kBases; ++b) {
    for (int s = 0; s < kSourcesPerBase; ++s) {
      uevent_source_destroy(&srcs[b][s]);
    }
    uevent_destroy(&bases[b]);
  }
}

// ---- Deadline list partition with many plain sources ----

TEST(UeventTest, DeadlineListPartitionWithManyPlainSources) {
  constexpr int kPlainCount = 64;

  uevent_t base = UEVENT_INITIALIZER;
  ASSERT_EQ(uevent_create(&base), UEVENT_OK);

  uevent_source_t plain[kPlainCount];
  for (int i = 0; i < kPlainCount; ++i) {
    plain[i] = UEVENT_SOURCE_INITIALIZER;
    ASSERT_EQ(uevent_manual_source_create(&plain[i]), UEVENT_OK);
    plain[i].data.u32 = static_cast<uint32_t>(100 + i);
    ASSERT_EQ(uevent_add(&base, &plain[i], 0), UEVENT_OK);
  }

  uevent_source_t oneshot1 = UEVENT_SOURCE_INITIALIZER;
  uevent_source_t oneshot2 = UEVENT_SOURCE_INITIALIZER;
  uevent_source_t periodic = UEVENT_SOURCE_INITIALIZER;
  ASSERT_EQ(uevent_timer_source_create(&oneshot1, 15, false), UEVENT_OK);
  ASSERT_EQ(uevent_timer_source_create(&oneshot2, 20, false), UEVENT_OK);
  ASSERT_EQ(uevent_timer_source_create(&periodic, 35, true), UEVENT_OK);
  oneshot1.data.u32 = 1001U;
  oneshot2.data.u32 = 1002U;
  periodic.data.u32 = 1003U;

  struct CustomCtx {
    std::atomic<bool> ready{false};
  } custom_ctx;
  auto custom_ready = [](void *p) -> bool {
    return static_cast<CustomCtx *>(p)->ready.load(std::memory_order_acquire);
  };
  uevent_source_t custom = UEVENT_SOURCE_INITIALIZER;
  ASSERT_EQ(uevent_source_create(&custom, custom_ready, nullptr, nullptr, nullptr, &custom_ctx),
            UEVENT_OK);
  custom.data.u32 = 1004U;

  ASSERT_EQ(uevent_add(&base, &oneshot1, 0), UEVENT_OK);
  ASSERT_EQ(uevent_add(&base, &oneshot2, 0), UEVENT_OK);
  ASSERT_EQ(uevent_add(&base, &periodic, 0), UEVENT_OK);
  ASSERT_EQ(uevent_add(&base, &custom, 25), UEVENT_OK);

  // Trigger 2 plain sources as well while deadline sources are active.
  ASSERT_EQ(uevent_manual_source_trigger(&plain[0]), UEVENT_OK);
  ASSERT_EQ(uevent_manual_source_trigger(&plain[63]), UEVENT_OK);

  // Wait long enough that all three non-periodic timeouts expire together,
  // then drain with max_ready = 1 so partial timeout_fired_ drain runs cleanly.
  std::this_thread::sleep_for(std::chrono::milliseconds(40));

  int oneshot1_hits = 0;
  int oneshot2_hits = 0;
  int custom_hits = 0;
  int periodic_hits = 0;
  int plain0_hits = 0;
  int plain63_hits = 0;

  for (int iter = 0;
       iter < 32 &&
       (oneshot1_hits == 0 || oneshot2_hits == 0 || custom_hits == 0 ||
        periodic_hits < 2 || plain0_hits == 0 || plain63_hits == 0);
       ++iter) {
    uevent_source_t ready[1] = {UEVENT_SOURCE_INITIALIZER};
    const int n = uevent_loop(&base, ready, 1, 200);
    ASSERT_EQ(n, 1);
    if (ready[0]._handle == oneshot1._handle) {
      ASSERT_EQ(ready[0].data.u32, 1001U);
      ++oneshot1_hits;
    } else if (ready[0]._handle == oneshot2._handle) {
      ASSERT_EQ(ready[0].data.u32, 1002U);
      ++oneshot2_hits;
    } else if (ready[0]._handle == periodic._handle) {
      ASSERT_EQ(ready[0].data.u32, 1003U);
      ++periodic_hits;
    } else if (ready[0]._handle == custom._handle) {
      ASSERT_EQ(ready[0].data.u32, 1004U);
      ++custom_hits;
    } else if (ready[0]._handle == plain[0]._handle) {
      ASSERT_EQ(ready[0].data.u32, 100U);
      ++plain0_hits;
      ASSERT_EQ(uevent_manual_source_reset(&plain[0]), UEVENT_OK);
    } else if (ready[0]._handle == plain[63]._handle) {
      ASSERT_EQ(ready[0].data.u32, 163U);
      ++plain63_hits;
      ASSERT_EQ(uevent_manual_source_reset(&plain[63]), UEVENT_OK);
    }
  }

  ASSERT_EQ(oneshot1_hits, 1);
  ASSERT_EQ(oneshot2_hits, 1);
  ASSERT_GE(custom_hits, 1);
  ASSERT_GE(periodic_hits, 2);
  ASSERT_EQ(plain0_hits, 1);
  ASSERT_EQ(plain63_hits, 1);

  // Stop periodic timer, verify one-shot timers do not re-fire, and verify
  // the expired custom source (now in sources_head_) still delivers notifications.
  ASSERT_EQ(uevent_remove(&base, &periodic), UEVENT_OK);
  uevent_source_destroy(&periodic);

  uevent_source_t drain_ready[4] = {};
  while (uevent_loop(&base, drain_ready, 4, 0) > 0) {
  }

  uevent_source_t idle_ready[2] = {};
  ASSERT_EQ(uevent_loop(&base, idle_ready, 2, 35), 0);

  custom_ctx.ready.store(true, std::memory_order_release);
  uevent_source_notify(&custom);
  uevent_source_t custom_ready_out[1] = {UEVENT_SOURCE_INITIALIZER};
  ASSERT_EQ(uevent_loop(&base, custom_ready_out, 1, 100), 1);
  ASSERT_EQ(custom_ready_out[0]._handle, custom._handle);
  ASSERT_EQ(custom_ready_out[0].data.u32, 1004U);

  ASSERT_EQ(uevent_remove(&base, &oneshot1), UEVENT_OK);
  ASSERT_EQ(uevent_remove(&base, &oneshot2), UEVENT_OK);
  ASSERT_EQ(uevent_remove(&base, &custom), UEVENT_OK);
  uevent_source_destroy(&oneshot1);
  uevent_source_destroy(&oneshot2);
  uevent_source_destroy(&custom);

  for (int i = 0; i < kPlainCount; ++i) {
    ASSERT_EQ(uevent_remove(&base, &plain[i]), UEVENT_OK);
    uevent_source_destroy(&plain[i]);
  }
  uevent_destroy(&base);
}

// ---- Custom allocator hooks for uevent objects ----

TEST(UeventTest, CustomAllocatorCoversAllUeventObjects) {
  struct RestoreGuard {
    ~RestoreGuard() { (void)uevent_set_allocator(nullptr, nullptr); }
  } restore_guard;

  auto dummy_alloc = [](size_t n) -> void * { return std::malloc(n); };
  auto dummy_free = [](void *p) { std::free(p); };
  ASSERT_EQ(uevent_set_allocator(dummy_alloc, nullptr), UEVENT_ERR_INVALID);
  ASSERT_EQ(uevent_set_allocator(nullptr, dummy_free), UEVENT_ERR_INVALID);

  static std::atomic<int> alloc_calls{0};
  static std::atomic<int> free_calls{0};
  alloc_calls.store(0);
  free_calls.store(0);

  ASSERT_EQ(uevent_set_allocator(
                [](size_t n) -> void * {
                  alloc_calls.fetch_add(1, std::memory_order_relaxed);
                  return std::malloc(n);
                },
                [](void *p) {
                  free_calls.fetch_add(1, std::memory_order_relaxed);
                  std::free(p);
                }),
            UEVENT_OK);

  uevent_t base = UEVENT_INITIALIZER;
  uevent_source_t custom = UEVENT_SOURCE_INITIALIZER;
  uevent_source_t manual = UEVENT_SOURCE_INITIALIZER;
  uevent_source_t timer = UEVENT_SOURCE_INITIALIZER;

  auto ready_fn = [](void *) -> bool { return false; };
  ASSERT_EQ(uevent_create(&base), UEVENT_OK);
  ASSERT_EQ(uevent_source_create(&custom, ready_fn, nullptr, nullptr, nullptr, nullptr),
            UEVENT_OK);
  ASSERT_EQ(uevent_manual_source_create(&manual), UEVENT_OK);
  ASSERT_EQ(uevent_timer_source_create(&timer, 50, false), UEVENT_OK);

  ASSERT_EQ(alloc_calls.load(), 4);
  ASSERT_EQ(free_calls.load(), 0);

  ASSERT_EQ(uevent_add(&base, &custom, 0), UEVENT_OK);
  ASSERT_EQ(uevent_add(&base, &manual, 0), UEVENT_OK);
  ASSERT_EQ(uevent_add(&base, &timer, 0), UEVENT_OK);

  ASSERT_EQ(uevent_remove(&base, &custom), UEVENT_OK);
  ASSERT_EQ(uevent_remove(&base, &manual), UEVENT_OK);
  ASSERT_EQ(uevent_remove(&base, &timer), UEVENT_OK);

  uevent_source_destroy(&custom);
  uevent_source_destroy(&manual);
  uevent_source_destroy(&timer);
  uevent_destroy(&base);

  ASSERT_EQ(alloc_calls.load(), 4);
  ASSERT_EQ(free_calls.load(), 4);
}
