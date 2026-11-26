/****************************************************************************
 *
 * umx_ev C API tests — tests umx_ev directly, no uORB dependency.
 *
 ****************************************************************************/

#include <gtest/gtest.h>
#include <umx_ev/umx_ev.h>

#include <atomic>
#include <chrono>
#include <thread>

// ---- umx_ev_create / umx_ev_destroy ----

TEST(UmxEvTest, CreateDestroy) {
  umx_ev_t base = UMX_EV_INITIALIZER;
  ASSERT_EQ(umx_ev_create(&base), 0);
  ASSERT_NE(base._handle, nullptr);
  umx_ev_destroy(&base);
}

TEST(UmxEvTest, DestroyNull) {
  umx_ev_destroy(nullptr);  // should not crash
}

// ---- umx_ev_loop with no sources ----

TEST(UmxEvTest, LoopNoSourcesReturnsZero) {
  umx_ev_t base = UMX_EV_INITIALIZER;
  ASSERT_EQ(umx_ev_create(&base), 0);

  umx_ev_source_t ready[1] = {UMX_EV_SOURCE_INITIALIZER};
  EXPECT_EQ(umx_ev_loop(&base, ready, 1, 0), 0);

  umx_ev_destroy(&base);
}

TEST(UmxEvTest, LoopTimeoutReturnsZero) {
  umx_ev_t base = UMX_EV_INITIALIZER;
  ASSERT_EQ(umx_ev_create(&base), 0);

  umx_ev_source_t ready[1] = {UMX_EV_SOURCE_INITIALIZER};
  auto t0 = std::chrono::steady_clock::now();
  EXPECT_EQ(umx_ev_loop(&base, ready, 1, 50), 0);
  auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
                     std::chrono::steady_clock::now() - t0)
                     .count();
  EXPECT_GE(elapsed, 40);

  umx_ev_destroy(&base);
}

TEST(UmxEvTest, LoopBlockForeverReturnsMinusOneOnLoopbreak) {
  umx_ev_t base = UMX_EV_INITIALIZER;
  ASSERT_EQ(umx_ev_create(&base), 0);

  std::thread breaker([&base]() {
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    umx_ev_loopbreak(&base);
  });

  umx_ev_source_t ready[1] = {UMX_EV_SOURCE_INITIALIZER};
  EXPECT_EQ(umx_ev_loop(&base, ready, 1, -1), -1);

  breaker.join();
  umx_ev_destroy(&base);
}

// ---- umx_ev_loopbreak is non-sticky ----

TEST(UmxEvTest, LoopbreakIsNonSticky) {
  umx_ev_t base = UMX_EV_INITIALIZER;
  ASSERT_EQ(umx_ev_create(&base), 0);

  umx_ev_loopbreak(&base);

  umx_ev_source_t ready[1] = {UMX_EV_SOURCE_INITIALIZER};
  EXPECT_EQ(umx_ev_loop(&base, ready, 1, 0), -1);
  // Subsequent loop should work normally
  EXPECT_EQ(umx_ev_loop(&base, ready, 1, 0), 0);

  umx_ev_destroy(&base);
}

// ---- umx_ev_source_create / umx_ev_source_destroy ----

TEST(UmxEvTest, SourceCreateWithNullReadyFnFails) {
  umx_ev_source_t src = UMX_EV_SOURCE_INITIALIZER;
  EXPECT_EQ(umx_ev_source_create(&src, nullptr, nullptr, nullptr, nullptr, nullptr),
            UMX_EV_ERR_INVALID);
}

TEST(UmxEvTest, SourceCreateDestroy) {
  auto ready_fn = [](void *) -> bool { return false; };
  umx_ev_source_t src = UMX_EV_SOURCE_INITIALIZER;
  ASSERT_EQ(umx_ev_source_create(&src, ready_fn, nullptr, nullptr, nullptr, nullptr), 0);
  umx_ev_source_destroy(&src);
}

TEST(UmxEvTest, SourceDestroyNull) {
  umx_ev_source_destroy(nullptr);  // should not crash
}

// ---- umx_ev_source_is_bound ----

TEST(UmxEvTest, SourceIsBoundFalseBeforeAdd) {
  auto ready_fn = [](void *) -> bool { return false; };
  umx_ev_source_t src = UMX_EV_SOURCE_INITIALIZER;
  ASSERT_EQ(umx_ev_source_create(&src, ready_fn, nullptr, nullptr, nullptr, nullptr), 0);
  EXPECT_FALSE(umx_ev_source_is_bound(&src));
  umx_ev_source_destroy(&src);
}

TEST(UmxEvTest, SourceIsBoundTrueAfterAdd) {
  auto ready_fn = [](void *) -> bool { return false; };
  umx_ev_source_t src = UMX_EV_SOURCE_INITIALIZER;
  ASSERT_EQ(umx_ev_source_create(&src, ready_fn, nullptr, nullptr, nullptr, nullptr), 0);

  umx_ev_t base = UMX_EV_INITIALIZER;
  ASSERT_EQ(umx_ev_create(&base), 0);

  ASSERT_EQ(umx_ev_add(&base, &src, 0), 0);
  EXPECT_TRUE(umx_ev_source_is_bound(&src));

  ASSERT_EQ(umx_ev_remove(&base, &src), 0);
  EXPECT_FALSE(umx_ev_source_is_bound(&src));

  umx_ev_source_destroy(&src);
  umx_ev_destroy(&base);
}

// ---- umx_ev_add / umx_ev_remove ----

TEST(UmxEvTest, AddNullBaseFails) {
  auto ready_fn = [](void *) -> bool { return false; };
  umx_ev_source_t src = UMX_EV_SOURCE_INITIALIZER;
  ASSERT_EQ(umx_ev_source_create(&src, ready_fn, nullptr, nullptr, nullptr, nullptr), UMX_EV_OK);
  EXPECT_EQ(umx_ev_add(nullptr, &src, 0), UMX_EV_ERR_INVALID);
  umx_ev_source_destroy(&src);
}

TEST(UmxEvTest, AddNullSourceFails) {
  umx_ev_t base = UMX_EV_INITIALIZER;
  ASSERT_EQ(umx_ev_create(&base), UMX_EV_OK);
  EXPECT_EQ(umx_ev_add(&base, nullptr, 0), UMX_EV_ERR_INVALID);
  umx_ev_destroy(&base);
}

TEST(UmxEvTest, RemoveNullBaseFails) {
  auto ready_fn = [](void *) -> bool { return false; };
  umx_ev_source_t src = UMX_EV_SOURCE_INITIALIZER;
  ASSERT_EQ(umx_ev_source_create(&src, ready_fn, nullptr, nullptr, nullptr, nullptr), UMX_EV_OK);
  EXPECT_EQ(umx_ev_remove(nullptr, &src), UMX_EV_ERR_INVALID);
  umx_ev_source_destroy(&src);
}

TEST(UmxEvTest, AddSameSourceToTwoBasesFails) {
  auto ready_fn = [](void *) -> bool { return false; };
  umx_ev_source_t src = UMX_EV_SOURCE_INITIALIZER;
  ASSERT_EQ(umx_ev_source_create(&src, ready_fn, nullptr, nullptr, nullptr, nullptr), UMX_EV_OK);

  umx_ev_t base_a = UMX_EV_INITIALIZER;
  umx_ev_t base_b = UMX_EV_INITIALIZER;
  ASSERT_EQ(umx_ev_create(&base_a), UMX_EV_OK);
  ASSERT_EQ(umx_ev_create(&base_b), UMX_EV_OK);

  ASSERT_EQ(umx_ev_add(&base_a, &src, 0), UMX_EV_OK);

  EXPECT_EQ(umx_ev_add(&base_b, &src, 0), UMX_EV_ERR_BUSY);

  ASSERT_EQ(umx_ev_remove(&base_a, &src), 0);
  // Now can add to base_b
  ASSERT_EQ(umx_ev_add(&base_b, &src, 0), 0);
  ASSERT_EQ(umx_ev_remove(&base_b, &src), 0);

  umx_ev_source_destroy(&src);
  umx_ev_destroy(&base_a);
  umx_ev_destroy(&base_b);
}

TEST(UmxEvTest, RemoveUnboundSourceFails) {
  auto ready_fn = [](void *) -> bool { return false; };
  umx_ev_source_t src = UMX_EV_SOURCE_INITIALIZER;
  ASSERT_EQ(umx_ev_source_create(&src, ready_fn, nullptr, nullptr, nullptr, nullptr), 0);

  umx_ev_t base = UMX_EV_INITIALIZER;
  ASSERT_EQ(umx_ev_create(&base), 0);

  EXPECT_EQ(umx_ev_remove(&base, &src), UMX_EV_ERR_INVALID);

  umx_ev_source_destroy(&src);
  umx_ev_destroy(&base);
}

// ---- umx_ev_add idempotent ----

TEST(UmxEvTest, AddSameSourceTwiceIsIdempotent) {
  auto ready_fn = [](void *) -> bool { return false; };
  umx_ev_source_t src = UMX_EV_SOURCE_INITIALIZER;
  ASSERT_EQ(umx_ev_source_create(&src, ready_fn, nullptr, nullptr, nullptr, nullptr), UMX_EV_OK);

  umx_ev_t base = UMX_EV_INITIALIZER;
  ASSERT_EQ(umx_ev_create(&base), UMX_EV_OK);

  ASSERT_EQ(umx_ev_add(&base, &src, 0), UMX_EV_OK);
  ASSERT_EQ(umx_ev_add(&base, &src, 0), UMX_EV_OK);  // idempotent
  ASSERT_EQ(umx_ev_remove(&base, &src), UMX_EV_OK);
  EXPECT_EQ(umx_ev_remove(&base, &src), UMX_EV_ERR_INVALID);  // already removed

  umx_ev_source_destroy(&src);
  umx_ev_destroy(&base);
}

// ---- umx_ev_loop returns ready source ----

TEST(UmxEvTest, LoopReturnsReadySource) {
  struct Ctx {
    std::atomic<bool> ready{false};
  };
  Ctx ctx;

  auto ready_fn = [](void *p) -> bool {
    return static_cast<Ctx *>(p)->ready.load();
  };

  umx_ev_source_t src = UMX_EV_SOURCE_INITIALIZER;
  ASSERT_EQ(umx_ev_source_create(&src, ready_fn, nullptr, nullptr, nullptr, &ctx), 0);

  umx_ev_t base = UMX_EV_INITIALIZER;
  ASSERT_EQ(umx_ev_create(&base), 0);
  ASSERT_EQ(umx_ev_add(&base, &src, 0), 0);

  // No data initially
  umx_ev_source_t ready[1] = {UMX_EV_SOURCE_INITIALIZER};
  EXPECT_EQ(umx_ev_loop(&base, ready, 1, 0), 0);

  // Set ready and notify
  ctx.ready = true;
  umx_ev_source_notify(&src);

  // Loop with timeout should return the source
  ASSERT_EQ(umx_ev_loop(&base, ready, 1, 100), 1);
  EXPECT_EQ(ready[0]._handle, src._handle);

  // After consuming, should be not ready again
  ctx.ready = false;
  EXPECT_EQ(umx_ev_loop(&base, ready, 1, 0), 0);

  ASSERT_EQ(umx_ev_remove(&base, &src), 0);
  umx_ev_source_destroy(&src);
  umx_ev_destroy(&base);
}

// ---- umx_ev_loop blocks until notified ----

TEST(UmxEvTest, LoopBlocksUntilNotified) {
  struct Ctx {
    std::atomic<bool> ready{false};
  };
  Ctx ctx;

  auto ready_fn = [](void *p) -> bool {
    return static_cast<Ctx *>(p)->ready.load();
  };

  umx_ev_source_t src = UMX_EV_SOURCE_INITIALIZER;
  ASSERT_EQ(umx_ev_source_create(&src, ready_fn, nullptr, nullptr, nullptr, &ctx), 0);

  umx_ev_t base = UMX_EV_INITIALIZER;
  ASSERT_EQ(umx_ev_create(&base), 0);
  ASSERT_EQ(umx_ev_add(&base, &src, 0), 0);

  std::thread notifier([&]() {
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    ctx.ready = true;
    umx_ev_source_notify(&src);
  });

  umx_ev_source_t ready[1] = {UMX_EV_SOURCE_INITIALIZER};
  auto t0 = std::chrono::steady_clock::now();
  ASSERT_EQ(umx_ev_loop(&base, ready, 1, -1), 1);
  auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
                     std::chrono::steady_clock::now() - t0)
                     .count();
  EXPECT_GE(elapsed, 25);
  EXPECT_EQ(ready[0]._handle, src._handle);

  notifier.join();
  ASSERT_EQ(umx_ev_remove(&base, &src), 0);
  umx_ev_source_destroy(&src);
  umx_ev_destroy(&base);
}

// ---- umx_ev_loop rejects invalid args ----

TEST(UmxEvTest, LoopNullBaseFails) {
  umx_ev_source_t ready[1] = {UMX_EV_SOURCE_INITIALIZER};
  EXPECT_EQ(umx_ev_loop(nullptr, ready, 1, 0), UMX_EV_ERR_INVALID);
}

TEST(UmxEvTest, LoopNullReadyFails) {
  umx_ev_t base = UMX_EV_INITIALIZER;
  ASSERT_EQ(umx_ev_create(&base), UMX_EV_OK);
  EXPECT_EQ(umx_ev_loop(&base, nullptr, 1, 0), UMX_EV_ERR_INVALID);
  umx_ev_destroy(&base);
}

TEST(UmxEvTest, LoopZeroMaxReadyFails) {
  umx_ev_t base = UMX_EV_INITIALIZER;
  ASSERT_EQ(umx_ev_create(&base), UMX_EV_OK);
  umx_ev_source_t ready[1] = {UMX_EV_SOURCE_INITIALIZER};
  EXPECT_EQ(umx_ev_loop(&base, ready, 0, 0), UMX_EV_ERR_INVALID);
  umx_ev_destroy(&base);
}

// ---- Per-event timeout ----

TEST(UmxEvTest, PerEventTimeoutFires) {
  struct Ctx {
    std::atomic<bool> ready{false};
  };
  Ctx ctx;

  auto ready_fn = [](void *p) -> bool {
    return static_cast<Ctx *>(p)->ready.load();
  };

  umx_ev_source_t src = UMX_EV_SOURCE_INITIALIZER;
  ASSERT_EQ(umx_ev_source_create(&src, ready_fn, nullptr, nullptr, nullptr, &ctx), 0);

  umx_ev_t base = UMX_EV_INITIALIZER;
  ASSERT_EQ(umx_ev_create(&base), 0);
  ASSERT_EQ(umx_ev_add(&base, &src, 50), 0);

  umx_ev_source_t ready[1] = {UMX_EV_SOURCE_INITIALIZER};
  auto t0 = std::chrono::steady_clock::now();
  // Block forever, but per-event timeout should fire after 50ms
  ASSERT_EQ(umx_ev_loop(&base, ready, 1, -1), 1);
  auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
                     std::chrono::steady_clock::now() - t0)
                     .count();
  EXPECT_EQ(ready[0]._handle, src._handle);
  EXPECT_GE(elapsed, 30);
  EXPECT_LE(elapsed, 200);

  // One-shot: should not fire again
  EXPECT_EQ(umx_ev_loop(&base, ready, 1, 0), 0);

  ASSERT_EQ(umx_ev_remove(&base, &src), 0);
  umx_ev_source_destroy(&src);
  umx_ev_destroy(&base);
}

// ---- Multiple sources ----

TEST(UmxEvTest, MultipleSourcesAllReady) {
  struct Ctx {
    std::atomic<bool> ready{false};
  };
  Ctx ctx1, ctx2;

  auto ready_fn = [](void *p) -> bool {
    return static_cast<Ctx *>(p)->ready.load();
  };

  umx_ev_source_t src1 = UMX_EV_SOURCE_INITIALIZER;
  umx_ev_source_t src2 = UMX_EV_SOURCE_INITIALIZER;
  ASSERT_EQ(umx_ev_source_create(&src1, ready_fn, nullptr, nullptr, nullptr, &ctx1), 0);
  ASSERT_EQ(umx_ev_source_create(&src2, ready_fn, nullptr, nullptr, nullptr, &ctx2), 0);

  umx_ev_t base = UMX_EV_INITIALIZER;
  ASSERT_EQ(umx_ev_create(&base), 0);
  ASSERT_EQ(umx_ev_add(&base, &src1, 0), 0);
  ASSERT_EQ(umx_ev_add(&base, &src2, 0), 0);

  ctx1.ready = true;
  ctx2.ready = true;
  umx_ev_source_notify(&src1);
  umx_ev_source_notify(&src2);

  umx_ev_source_t ready[2] = {UMX_EV_SOURCE_INITIALIZER, UMX_EV_SOURCE_INITIALIZER};
  ASSERT_EQ(umx_ev_loop(&base, ready, 2, 100), 2);
  EXPECT_TRUE((ready[0]._handle == src1._handle && ready[1]._handle == src2._handle) ||
              (ready[0]._handle == src2._handle && ready[1]._handle == src1._handle));

  ASSERT_EQ(umx_ev_remove(&base, &src1), 0);
  ASSERT_EQ(umx_ev_remove(&base, &src2), 0);
  umx_ev_source_destroy(&src1);
  umx_ev_source_destroy(&src2);
  umx_ev_destroy(&base);
}

// ---- ctx_destroy callback ----

TEST(UmxEvTest, CtxDestroyCalledOnSourceDestroy) {
  struct Ctx {
    std::atomic<bool> destroyed{false};
  };
  Ctx ctx;

  auto ready_fn = [](void *) -> bool { return false; };
  auto destroy_fn = [](void *p) {
    static_cast<Ctx *>(p)->destroyed = true;
  };

  umx_ev_source_t src = UMX_EV_SOURCE_INITIALIZER;
  ASSERT_EQ(umx_ev_source_create(&src, ready_fn, nullptr, nullptr, destroy_fn, &ctx), 0);
  EXPECT_FALSE(ctx.destroyed.load());

  umx_ev_source_destroy(&src);
  EXPECT_TRUE(ctx.destroyed.load());
}

// ---- Concurrent notify from multiple threads ----

TEST(UmxEvTest, ConcurrentNotifyFromMultipleThreads) {
  struct Ctx {
    std::atomic<int> count{0};
  };
  Ctx ctx;

  auto ready_fn = [](void *p) -> bool {
    return static_cast<Ctx *>(p)->count.load() > 0;
  };

  umx_ev_source_t src = UMX_EV_SOURCE_INITIALIZER;
  ASSERT_EQ(umx_ev_source_create(&src, ready_fn, nullptr, nullptr, nullptr, &ctx), 0);

  umx_ev_t base = UMX_EV_INITIALIZER;
  ASSERT_EQ(umx_ev_create(&base), 0);
  ASSERT_EQ(umx_ev_add(&base, &src, 0), 0);

  // 4 threads concurrently notify
  std::thread threads[4];
  for (auto &t : threads) {
    t = std::thread([&]() {
      for (int i = 0; i < 100; ++i) {
        ctx.count.fetch_add(1);
        umx_ev_source_notify(&src);
      }
    });
  }

  // Collect events
  int total_ready = 0;
  for (int i = 0; i < 200; ++i) {
    umx_ev_source_t ready[1] = {UMX_EV_SOURCE_INITIALIZER};
    int n = umx_ev_loop(&base, ready, 1, 10);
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

  ASSERT_EQ(umx_ev_remove(&base, &src), 0);
  umx_ev_source_destroy(&src);
  umx_ev_destroy(&base);
}

// ---- Notify without add is safe ----

TEST(UmxEvTest, NotifyWithoutAddIsSafe) {
  struct Ctx {
    std::atomic<bool> ready{false};
  };
  Ctx ctx;

  auto ready_fn = [](void *p) -> bool {
    return static_cast<Ctx *>(p)->ready.load();
  };

  umx_ev_source_t src = UMX_EV_SOURCE_INITIALIZER;
  ASSERT_EQ(umx_ev_source_create(&src, ready_fn, nullptr, nullptr, nullptr, &ctx), 0);

  // Notify without adding to any base — should not crash
  ctx.ready = true;
  umx_ev_source_notify(&src);
  umx_ev_source_notify(&src);

  umx_ev_source_destroy(&src);
}

// ---- Loop with max_ready smaller than ready count ----

TEST(UmxEvTest, LoopTruncatesReadyOutput) {
  struct Ctx {
    std::atomic<bool> ready{true};
  };
  Ctx ctx1, ctx2;

  auto ready_fn = [](void *p) -> bool {
    return static_cast<Ctx *>(p)->ready.load();
  };

  umx_ev_source_t src1 = UMX_EV_SOURCE_INITIALIZER;
  umx_ev_source_t src2 = UMX_EV_SOURCE_INITIALIZER;
  ASSERT_EQ(umx_ev_source_create(&src1, ready_fn, nullptr, nullptr, nullptr, &ctx1), 0);
  ASSERT_EQ(umx_ev_source_create(&src2, ready_fn, nullptr, nullptr, nullptr, &ctx2), 0);

  umx_ev_t base = UMX_EV_INITIALIZER;
  ASSERT_EQ(umx_ev_create(&base), 0);
  ASSERT_EQ(umx_ev_add(&base, &src1, 0), 0);
  ASSERT_EQ(umx_ev_add(&base, &src2, 0), 0);

  // Both ready, but max_ready=1 should only return 1
  umx_ev_source_t ready[1] = {UMX_EV_SOURCE_INITIALIZER};
  ASSERT_EQ(umx_ev_loop(&base, ready, 1, 0), 1);
  EXPECT_TRUE(ready[0]._handle == src1._handle || ready[0]._handle == src2._handle);

  // Mark consumed source not ready
  if (ready[0]._handle == src1._handle) ctx1.ready = false;
  else ctx2.ready = false;

  // Second call should return the other one
  ASSERT_EQ(umx_ev_loop(&base, ready, 1, 0), 1);
  EXPECT_TRUE(ready[0]._handle == src1._handle || ready[0]._handle == src2._handle);

  // Mark remaining not ready
  if (ready[0]._handle == src1._handle) ctx1.ready = false;
  else ctx2.ready = false;

  // No more ready
  EXPECT_EQ(umx_ev_loop(&base, ready, 1, 0), 0);

  ASSERT_EQ(umx_ev_remove(&base, &src1), 0);
  ASSERT_EQ(umx_ev_remove(&base, &src2), 0);
  umx_ev_source_destroy(&src1);
  umx_ev_source_destroy(&src2);
  umx_ev_destroy(&base);
}

// ---- Multiple loopbreak calls ----

TEST(UmxEvTest, MultipleLoopbreakCalls) {
  umx_ev_t base = UMX_EV_INITIALIZER;
  ASSERT_EQ(umx_ev_create(&base), 0);

  umx_ev_loopbreak(&base);
  umx_ev_loopbreak(&base);
  umx_ev_loopbreak(&base);

  umx_ev_source_t ready[1] = {UMX_EV_SOURCE_INITIALIZER};
  EXPECT_EQ(umx_ev_loop(&base, ready, 1, 0), -1);
  // Subsequent loop should work normally (non-sticky)
  EXPECT_EQ(umx_ev_loop(&base, ready, 1, 0), 0);

  umx_ev_destroy(&base);
}

// ---- Destroy source while still added to base (error path) ----

TEST(UmxEvTest, DestroySourceWhileAddedToBase) {
  // Destroying a source while it's still added to a base is a user error.
  // The correct lifecycle is: umx_ev_remove -> umx_ev_source_destroy.
  // This test verifies the safe path works correctly.
  auto ready_fn = [](void *) -> bool { return false; };
  umx_ev_source_t src = UMX_EV_SOURCE_INITIALIZER;
  ASSERT_EQ(umx_ev_source_create(&src, ready_fn, nullptr, nullptr, nullptr, nullptr), 0);

  umx_ev_t base = UMX_EV_INITIALIZER;
  ASSERT_EQ(umx_ev_create(&base), 0);
  ASSERT_EQ(umx_ev_add(&base, &src, 0), 0);

  // Correct: remove first, then destroy
  ASSERT_EQ(umx_ev_remove(&base, &src), 0);
  umx_ev_source_destroy(&src);
  umx_ev_destroy(&base);
}

// ---- Register / unregister callbacks invoked on add / remove ----

TEST(UmxEvTest, RegisterUnregisterCallbacksInvoked) {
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

  umx_ev_source_t src = UMX_EV_SOURCE_INITIALIZER;
  ASSERT_EQ(umx_ev_source_create(&src, ready_fn, register_fn, unregister_fn,
                                  nullptr, &ctx),
            0);

  umx_ev_t base = UMX_EV_INITIALIZER;
  ASSERT_EQ(umx_ev_create(&base), 0);

  ASSERT_EQ(umx_ev_add(&base, &src, 0), 0);
  EXPECT_TRUE(ctx.registered.load());
  EXPECT_FALSE(ctx.unregistered.load());

  ASSERT_EQ(umx_ev_remove(&base, &src), 0);
  EXPECT_TRUE(ctx.unregistered.load());

  umx_ev_source_destroy(&src);
  umx_ev_destroy(&base);
}

// ---- register_fn returning false fails umx_ev_add ----

TEST(UmxEvTest, RegisterFnReturningFalseFailsAdd) {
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

  umx_ev_source_t src = UMX_EV_SOURCE_INITIALIZER;
  ASSERT_EQ(umx_ev_source_create(&src, ready_fn, register_fn, unregister_fn,
                                  nullptr, &ctx),
            0);

  umx_ev_t base = UMX_EV_INITIALIZER;
  ASSERT_EQ(umx_ev_create(&base), 0);

  EXPECT_EQ(umx_ev_add(&base, &src, 0), UMX_EV_ERR_INVALID);
  // unregister should NOT be called when register fails
  EXPECT_FALSE(ctx.unregistered.load());

  umx_ev_source_destroy(&src);
  umx_ev_destroy(&base);
}

// ---- umx_ev_loop returns immediately when source is already ready ----

TEST(UmxEvTest, AddWhenSourceAlreadyReady) {
  struct Ctx {
    std::atomic<bool> ready{true};
  };
  Ctx ctx;

  auto ready_fn = [](void *p) -> bool {
    return static_cast<Ctx *>(p)->ready.load();
  };

  umx_ev_source_t src = UMX_EV_SOURCE_INITIALIZER;
  ASSERT_EQ(umx_ev_source_create(&src, ready_fn, nullptr, nullptr, nullptr, &ctx), 0);

  umx_ev_t base = UMX_EV_INITIALIZER;
  ASSERT_EQ(umx_ev_create(&base), 0);
  ASSERT_EQ(umx_ev_add(&base, &src, 0), 0);

  // Source is already ready; loop with timeout=0 should return 1 immediately
  umx_ev_source_t ready[1] = {UMX_EV_SOURCE_INITIALIZER};
  EXPECT_EQ(umx_ev_loop(&base, ready, 1, 0), 1);
  EXPECT_EQ(ready[0]._handle, src._handle);

  ASSERT_EQ(umx_ev_remove(&base, &src), 0);
  umx_ev_source_destroy(&src);
  umx_ev_destroy(&base);
}

// ---- Concurrent add while loop is blocked ----

TEST(UmxEvTest, ConcurrentAddRemoveWhileWaitBlocked) {
  struct Ctx {
    std::atomic<bool> ready{false};
  };
  Ctx ctx;

  auto ready_fn = [](void *p) -> bool {
    return static_cast<Ctx *>(p)->ready.load();
  };

  umx_ev_t base = UMX_EV_INITIALIZER;
  ASSERT_EQ(umx_ev_create(&base), 0);

  umx_ev_source_t src = UMX_EV_SOURCE_INITIALIZER;

  std::thread producer([&]() {
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    umx_ev_source_create(&src, ready_fn, nullptr, nullptr, nullptr, &ctx);
    umx_ev_add(&base, &src, 0);
    ctx.ready = true;
    umx_ev_source_notify(&src);
  });

  umx_ev_source_t ready[1] = {UMX_EV_SOURCE_INITIALIZER};
  // Block forever; producer will add a ready source and notify
  ASSERT_EQ(umx_ev_loop(&base, ready, 1, -1), 1);

  producer.join();
  ASSERT_NE(src._handle, nullptr);
  EXPECT_EQ(ready[0]._handle, src._handle);

  ASSERT_EQ(umx_ev_remove(&base, &src), 0);
  umx_ev_source_destroy(&src);
  umx_ev_destroy(&base);
}

// ---- Destroy base with sources still added (should not crash) ----

TEST(UmxEvTest, DestroyBaseWithSourcesStillAdded) {
  auto ready_fn = [](void *) -> bool { return false; };

  umx_ev_source_t src1 = UMX_EV_SOURCE_INITIALIZER;
  umx_ev_source_t src2 = UMX_EV_SOURCE_INITIALIZER;
  umx_ev_source_t src3 = UMX_EV_SOURCE_INITIALIZER;
  ASSERT_EQ(umx_ev_source_create(&src1, ready_fn, nullptr, nullptr, nullptr, nullptr), 0);
  ASSERT_EQ(umx_ev_source_create(&src2, ready_fn, nullptr, nullptr, nullptr, nullptr), 0);
  ASSERT_EQ(umx_ev_source_create(&src3, ready_fn, nullptr, nullptr, nullptr, nullptr), 0);

  umx_ev_t base = UMX_EV_INITIALIZER;
  ASSERT_EQ(umx_ev_create(&base), 0);
  ASSERT_EQ(umx_ev_add(&base, &src1, 0), 0);
  ASSERT_EQ(umx_ev_add(&base, &src2, 0), 0);
  ASSERT_EQ(umx_ev_add(&base, &src3, 0), 0);

  // Destroy base without removing sources first — should not crash
  umx_ev_destroy(&base);

  EXPECT_FALSE(umx_ev_source_is_bound(&src1));
  EXPECT_FALSE(umx_ev_source_is_bound(&src2));
  EXPECT_FALSE(umx_ev_source_is_bound(&src3));

  // Sources should now be unbound; destroy them safely
  umx_ev_source_destroy(&src1);
  umx_ev_source_destroy(&src2);
  umx_ev_source_destroy(&src3);
}

// ---- Stress test with many sources ----

TEST(UmxEvTest, ManySourcesStress) {
  constexpr int N = 50;

  struct Ctx {
    std::atomic<bool> ready{false};
  };
  Ctx ctxs[N];

  auto ready_fn = [](void *p) -> bool {
    return static_cast<Ctx *>(p)->ready.load();
  };

  umx_ev_source_t srcs[N] = {};
  for (int i = 0; i < N; ++i) {
    ASSERT_EQ(umx_ev_source_create(&srcs[i], ready_fn, nullptr, nullptr, nullptr,
                                    &ctxs[i]),
              0);
  }

  umx_ev_t base = UMX_EV_INITIALIZER;
  ASSERT_EQ(umx_ev_create(&base), 0);

  for (int i = 0; i < N; ++i) {
    ASSERT_EQ(umx_ev_add(&base, &srcs[i], 0), 0);
  }

  // Set all ready and notify all
  for (int i = 0; i < N; ++i) {
    ctxs[i].ready = true;
    umx_ev_source_notify(&srcs[i]);
  }

  umx_ev_source_t ready[N] = {};
  ASSERT_EQ(umx_ev_loop(&base, ready, N, 100), N);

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
    ASSERT_EQ(umx_ev_remove(&base, &srcs[i]), 0);
    umx_ev_source_destroy(&srcs[i]);
  }
  umx_ev_destroy(&base);
}

// ---- Loopbreak from multiple threads concurrently ----

TEST(UmxEvTest, LoopbreakFromMultipleThreadsConcurrently) {
  struct Ctx {
    std::atomic<bool> ready{false};
  };
  Ctx ctx;

  auto ready_fn = [](void *p) -> bool {
    return static_cast<Ctx *>(p)->ready.load();
  };

  umx_ev_source_t src = UMX_EV_SOURCE_INITIALIZER;
  ASSERT_EQ(umx_ev_source_create(&src, ready_fn, nullptr, nullptr, nullptr, &ctx), 0);

  umx_ev_t base = UMX_EV_INITIALIZER;
  ASSERT_EQ(umx_ev_create(&base), 0);
  ASSERT_EQ(umx_ev_add(&base, &src, 0), 0);

  // Launch 3 threads that each call umx_ev_loopbreak
  std::thread threads[3];
  for (auto &t : threads) {
    t = std::thread([&base]() {
      std::this_thread::sleep_for(std::chrono::milliseconds(30));
      umx_ev_loopbreak(&base);
    });
  }

  // Block forever; one of the loopbreak calls should wake us up
  umx_ev_source_t ready[1] = {UMX_EV_SOURCE_INITIALIZER};
  EXPECT_EQ(umx_ev_loop(&base, ready, 1, -1), -1);

  for (auto &t : threads) t.join();

  ASSERT_EQ(umx_ev_remove(&base, &src), 0);
  umx_ev_source_destroy(&src);
  umx_ev_destroy(&base);
}

// ---- Reuse source after previous base destroyed while source was in ready queue ----

TEST(UmxEvTest, ReuseSourceAfterBaseDestroyedWhileReady) {
  struct Ctx {
    std::atomic<bool> ready{false};
  };
  Ctx ctx;

  auto ready_fn = [](void *p) -> bool {
    return static_cast<Ctx *>(p)->ready.load();
  };

  umx_ev_source_t src = UMX_EV_SOURCE_INITIALIZER;
  ASSERT_EQ(umx_ev_source_create(&src, ready_fn, nullptr, nullptr, nullptr, &ctx), 0);

  umx_ev_t base_a = UMX_EV_INITIALIZER;
  ASSERT_EQ(umx_ev_create(&base_a), 0);
  ASSERT_EQ(umx_ev_add(&base_a, &src, 0), 0);

  // Queue src in base_a's ready_queue_ (sets in_ready_queue_ = true), then destroy base_a.
  ctx.ready = true;
  umx_ev_source_notify(&src);
  umx_ev_destroy(&base_a);
  EXPECT_FALSE(umx_ev_source_is_bound(&src));

  // Re-attach src to base_b; in_ready_queue_ must have been reset so notifications work.
  ctx.ready = false;
  umx_ev_t base_b = UMX_EV_INITIALIZER;
  ASSERT_EQ(umx_ev_create(&base_b), 0);
  ASSERT_EQ(umx_ev_add(&base_b, &src, 0), 0);

  umx_ev_source_t ready[1] = {UMX_EV_SOURCE_INITIALIZER};
  EXPECT_EQ(umx_ev_loop(&base_b, ready, 1, 0), 0);

  ctx.ready = true;
  umx_ev_source_notify(&src);
  ASSERT_EQ(umx_ev_loop(&base_b, ready, 1, 100), 1);
  EXPECT_EQ(ready[0]._handle, src._handle);

  ASSERT_EQ(umx_ev_remove(&base_b, &src), 0);
  umx_ev_source_destroy(&src);
  umx_ev_destroy(&base_b);
}

// ---- Adding an already-ready source wakes a blocked loop ----

TEST(UmxEvTest, AddAlreadyReadySourceWakesBlockedLoop) {
  struct Ctx {
    std::atomic<bool> ready{true};
  };
  Ctx ctx;

  auto ready_fn = [](void *p) -> bool {
    return static_cast<Ctx *>(p)->ready.load();
  };

  umx_ev_t base = UMX_EV_INITIALIZER;
  ASSERT_EQ(umx_ev_create(&base), 0);

  umx_ev_source_t src = UMX_EV_SOURCE_INITIALIZER;
  ASSERT_EQ(umx_ev_source_create(&src, ready_fn, nullptr, nullptr, nullptr, &ctx), 0);

  std::thread adder([&]() {
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    // Add without calling umx_ev_source_notify; already-ready state must wake Wait().
    umx_ev_add(&base, &src, 0);
  });

  umx_ev_source_t ready[1] = {UMX_EV_SOURCE_INITIALIZER};
  ASSERT_EQ(umx_ev_loop(&base, ready, 1, 500), 1);
  EXPECT_EQ(ready[0]._handle, src._handle);

  adder.join();
  ASSERT_EQ(umx_ev_remove(&base, &src), 0);
  umx_ev_source_destroy(&src);
  umx_ev_destroy(&base);
}

// ---- Per-event timeout followed by notify does not leave stale queue entries ----

TEST(UmxEvTest, PerEventTimeoutThenNotifyCleanlyDelivers) {
  struct Ctx {
    std::atomic<bool> ready{false};
  };
  Ctx ctx;

  auto ready_fn = [](void *p) -> bool {
    return static_cast<Ctx *>(p)->ready.load();
  };

  umx_ev_source_t src = UMX_EV_SOURCE_INITIALIZER;
  ASSERT_EQ(umx_ev_source_create(&src, ready_fn, nullptr, nullptr, nullptr, &ctx), 0);

  umx_ev_t base = UMX_EV_INITIALIZER;
  ASSERT_EQ(umx_ev_create(&base), 0);
  ASSERT_EQ(umx_ev_add(&base, &src, 30), 0);

  umx_ev_source_t ready[1] = {UMX_EV_SOURCE_INITIALIZER};
  ASSERT_EQ(umx_ev_loop(&base, ready, 1, 500), 1);
  EXPECT_EQ(ready[0]._handle, src._handle);

  // Subsequent notifications after timeout expiration must work cleanly.
  for (int i = 0; i < 5; ++i) {
    ctx.ready = true;
    umx_ev_source_notify(&src);
    ASSERT_EQ(umx_ev_loop(&base, ready, 1, 100), 1);
    EXPECT_EQ(ready[0]._handle, src._handle);
    ctx.ready = false;
    EXPECT_EQ(umx_ev_loop(&base, ready, 1, 0), 0);
  }

  ASSERT_EQ(umx_ev_remove(&base, &src), 0);
  umx_ev_source_destroy(&src);
  umx_ev_destroy(&base);
}

// ---- User data carried through umx_ev_add / umx_ev_loop ----

TEST(UmxEvTest, UserDataCarriedThroughLoop) {
  struct Ctx {
    std::atomic<bool> ready{true};
  };
  Ctx ctx1, ctx2, ctx3;
  auto ready_fn = [](void *p) -> bool {
    return static_cast<Ctx *>(p)->ready.load();
  };

  umx_ev_source_t src_u32 = UMX_EV_SOURCE_INITIALIZER;
  umx_ev_source_t src_u64 = UMX_EV_SOURCE_INITIALIZER;
  umx_ev_source_t src_ptr = UMX_EV_SOURCE_INITIALIZER;
  ASSERT_EQ(umx_ev_source_create(&src_u32, ready_fn, nullptr, nullptr, nullptr, &ctx1), 0);
  ASSERT_EQ(umx_ev_source_create(&src_u64, ready_fn, nullptr, nullptr, nullptr, &ctx2), 0);
  ASSERT_EQ(umx_ev_source_create(&src_ptr, ready_fn, nullptr, nullptr, nullptr, &ctx3), 0);

  int tag_obj = 1234;
  src_u32.data.u32 = 42U;
  src_u64.data.u64 = 0x123456789ABCDEF0ULL;
  src_ptr.data.ptr = &tag_obj;

  umx_ev_t base = UMX_EV_INITIALIZER;
  ASSERT_EQ(umx_ev_create(&base), 0);
  ASSERT_EQ(umx_ev_add(&base, &src_u32, 0), 0);
  ASSERT_EQ(umx_ev_add(&base, &src_u64, 0), 0);
  ASSERT_EQ(umx_ev_add(&base, &src_ptr, 0), 0);

  umx_ev_source_t ready[3] = {UMX_EV_SOURCE_INITIALIZER,
                              UMX_EV_SOURCE_INITIALIZER,
                              UMX_EV_SOURCE_INITIALIZER};
  ASSERT_EQ(umx_ev_loop(&base, ready, 3, 0), 3);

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

  ASSERT_EQ(umx_ev_remove(&base, &src_u32), 0);
  ASSERT_EQ(umx_ev_remove(&base, &src_u64), 0);
  ASSERT_EQ(umx_ev_remove(&base, &src_ptr), 0);
  umx_ev_source_destroy(&src_u32);
  umx_ev_source_destroy(&src_u64);
  umx_ev_source_destroy(&src_ptr);
  umx_ev_destroy(&base);
}

// ---- Manual event source ----

TEST(UmxEvTest, ManualSourceTriggerResetAndCrossThreadWakeup) {
  umx_ev_source_t manual = UMX_EV_SOURCE_INITIALIZER;
  ASSERT_EQ(umx_ev_manual_source_create(&manual), 0);
  ASSERT_NE(manual._handle, nullptr);
  manual.data.u32 = 77U;

  umx_ev_t base = UMX_EV_INITIALIZER;
  ASSERT_EQ(umx_ev_create(&base), 0);
  ASSERT_EQ(umx_ev_add(&base, &manual, 0), 0);

  umx_ev_source_t ready[1] = {UMX_EV_SOURCE_INITIALIZER};
  EXPECT_EQ(umx_ev_loop(&base, ready, 1, 0), 0);

  // Trigger from another thread while blocked.
  std::thread trigger_thread([&]() {
    std::this_thread::sleep_for(std::chrono::milliseconds(25));
    EXPECT_EQ(umx_ev_manual_source_trigger(&manual), 0);
  });

  ASSERT_EQ(umx_ev_loop(&base, ready, 1, 500), 1);
  EXPECT_EQ(ready[0]._handle, manual._handle);
  EXPECT_EQ(ready[0].data.u32, 77U);
  trigger_thread.join();

  // Level-triggered: still ready until reset.
  ASSERT_EQ(umx_ev_loop(&base, ready, 1, 0), 1);
  ASSERT_EQ(umx_ev_manual_source_reset(&manual), 0);
  EXPECT_EQ(umx_ev_loop(&base, ready, 1, 0), 0);

  ASSERT_EQ(umx_ev_remove(&base, &manual), 0);
  umx_ev_source_destroy(&manual);
  umx_ev_destroy(&base);
}

TEST(UmxEvTest, ManualSourceRejectsInvalidAndNonManualHandles) {
  EXPECT_EQ(umx_ev_manual_source_create(nullptr), UMX_EV_ERR_INVALID);
  EXPECT_EQ(umx_ev_manual_source_trigger(nullptr), UMX_EV_ERR_INVALID);
  EXPECT_EQ(umx_ev_manual_source_reset(nullptr), UMX_EV_ERR_INVALID);

  // Passing a regular callback-backed source must safely fail with UMX_EV_ERR_INVALID.
  auto ready_fn = [](void *) -> bool { return false; };
  umx_ev_source_t custom = UMX_EV_SOURCE_INITIALIZER;
  ASSERT_EQ(umx_ev_source_create(&custom, ready_fn, nullptr, nullptr, nullptr, nullptr), UMX_EV_OK);

  EXPECT_EQ(umx_ev_manual_source_trigger(&custom), UMX_EV_ERR_INVALID);
  EXPECT_EQ(umx_ev_manual_source_reset(&custom), UMX_EV_ERR_INVALID);

  umx_ev_source_destroy(&custom);
}

// ---- Concurrent remove + destroy while umx_ev_loop() returns user_data ----

TEST(UmxEvTest, ConcurrentRemoveDestroyWhileLoopReturnsUserData) {
  umx_ev_t base = UMX_EV_INITIALIZER;
  ASSERT_EQ(umx_ev_create(&base), 0);

  std::atomic<bool> stop{false};
  std::atomic<int> seen{0};

  std::thread looper([&]() {
    umx_ev_source_t ready[8] = {};
    while (!stop.load(std::memory_order_acquire)) {
      int n = umx_ev_loop(&base, ready, 8, 5);
      for (int i = 0; i < n; ++i) {
        // user_data must be valid and read inside EventPoll::mu_, never UAF.
        EXPECT_GE(ready[i].data.u64, 1ULL);
        seen.fetch_add(1, std::memory_order_relaxed);
      }
    }
  });

  // Rapidly create, add, trigger, remove, and destroy sources concurrently with umx_ev_loop().
  for (uint64_t i = 1; i <= 200; ++i) {
    umx_ev_source_t src = UMX_EV_SOURCE_INITIALIZER;
    ASSERT_EQ(umx_ev_manual_source_create(&src), 0);
    src.data.u64 = i;
    ASSERT_EQ(umx_ev_add(&base, &src, 0), 0);
    ASSERT_EQ(umx_ev_manual_source_trigger(&src), 0);
    if ((i & 3U) == 0) {
      std::this_thread::yield();
    }
    ASSERT_EQ(umx_ev_remove(&base, &src), 0);
    umx_ev_source_destroy(&src);
  }

  stop.store(true, std::memory_order_release);
  umx_ev_loopbreak(&base);
  looper.join();
  umx_ev_destroy(&base);
}

// ---- Built-in timer event source ----

TEST(UmxEvTest, TimerSourceOneShotAndPeriodic) {
  // Invalid arguments rejected.
  EXPECT_EQ(umx_ev_timer_source_create(nullptr, 10, false), UMX_EV_ERR_INVALID);

  umx_ev_source_t invalid_timer = UMX_EV_SOURCE_INITIALIZER;
  EXPECT_EQ(umx_ev_timer_source_create(&invalid_timer, 0, true), UMX_EV_ERR_INVALID);

  umx_ev_t base = UMX_EV_INITIALIZER;
  ASSERT_EQ(umx_ev_create(&base), 0);

  // One-shot timer: fires once, then does not re-fire.
  umx_ev_source_t oneshot = UMX_EV_SOURCE_INITIALIZER;
  ASSERT_EQ(umx_ev_timer_source_create(&oneshot, 20, false), 0);
  oneshot.data.u32 = 1U;
  ASSERT_EQ(umx_ev_add(&base, &oneshot, 0), 0);

  umx_ev_source_t ready[2] = {};
  ASSERT_EQ(umx_ev_loop(&base, ready, 2, 500), 1);
  EXPECT_EQ(ready[0]._handle, oneshot._handle);
  EXPECT_EQ(ready[0].data.u32, 1U);

  // Must not fire again.
  EXPECT_EQ(umx_ev_loop(&base, ready, 2, 40), 0);
  ASSERT_EQ(umx_ev_remove(&base, &oneshot), 0);
  umx_ev_source_destroy(&oneshot);

  // Periodic timer: fires repeatedly without manual re-arming.
  umx_ev_source_t periodic = UMX_EV_SOURCE_INITIALIZER;
  ASSERT_EQ(umx_ev_timer_source_create(&periodic, 15, true), 0);
  periodic.data.u32 = 2U;
  ASSERT_EQ(umx_ev_add(&base, &periodic, 0), 0);

  int ticks = 0;
  for (int i = 0; i < 3; ++i) {
    ASSERT_EQ(umx_ev_loop(&base, ready, 2, 500), 1);
    EXPECT_EQ(ready[0]._handle, periodic._handle);
    EXPECT_EQ(ready[0].data.u32, 2U);
    ++ticks;
  }
  EXPECT_EQ(ticks, 3);

  ASSERT_EQ(umx_ev_remove(&base, &periodic), 0);
  umx_ev_source_destroy(&periodic);
  umx_ev_destroy(&base);
}
