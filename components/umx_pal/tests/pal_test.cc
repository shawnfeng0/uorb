#include <umx_pal/pal.h>

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <thread>

namespace {

using namespace umx::pal;

class WallTimer {
 public:
  WallTimer() : start_(std::chrono::steady_clock::now()) {}
  uint64_t ElapsedMs() const {
    return static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - start_)
            .count());
  }

 private:
  std::chrono::steady_clock::time_point start_;
};

class ThreadBarrier {
 public:
  explicit ThreadBarrier(int n) : remaining_(n) {}
  void Wait() {
    LockGuard<Mutex> lk(mu_);
    if (--remaining_ == 0) {
      cv_.NotifyAll();
    } else {
      cv_.Wait(mu_, [this] { return remaining_ == 0; });
    }
  }

 private:
  Mutex mu_;
  CondVar cv_;
  int remaining_;
};

std::atomic<uint64_t> g_fake_now_ns{0};
uint64_t FakeClockRead() { return g_fake_now_ns.load(std::memory_order_acquire); }

struct ScopedClockReset {
  ~ScopedClockReset() { SetClockHook(nullptr); }
};

std::atomic<size_t> g_custom_allocs{0};
std::atomic<size_t> g_custom_frees{0};
std::atomic<bool> g_fail_alloc{false};

void *CountingAlloc(size_t size) {
  if (g_fail_alloc.load(std::memory_order_acquire)) {
    return nullptr;
  }
  g_custom_allocs.fetch_add(1, std::memory_order_relaxed);
  return ::malloc(size);
}

void CountingFree(void *ptr) {
  if (ptr) {
    g_custom_frees.fetch_add(1, std::memory_order_relaxed);
    ::free(ptr);
  }
}

struct ScopedAllocatorReset {
  ~ScopedAllocatorReset() {
    g_fail_alloc.store(false, std::memory_order_release);
    SetAllocator(nullptr, nullptr);
  }
};

}  // namespace

TEST(UmxPalTest, MonotonicClockIsNonDecreasing) {
  EXPECT_FALSE(HasClockHook());
  uint64_t prev = MonotonicTimeNs();
  EXPECT_GT(prev, 0u);
  for (int i = 0; i < 1000; ++i) {
    CpuRelax();
    const uint64_t cur = MonotonicTimeNs();
    ASSERT_GE(cur, prev);
    prev = cur;
  }
  ThreadYield();
  EXPECT_GE(MonotonicTimeNs(), prev);
}

TEST(UmxPalTest, PluggableSimTimeClockHookAndFastTimeout) {
  ScopedClockReset guard;
  g_fake_now_ns.store(1000ULL * kNsPerMs, std::memory_order_release);
  SetClockHook(&FakeClockRead);
  ASSERT_TRUE(HasClockHook());
  EXPECT_EQ(MonotonicTimeNs(), 1000ULL * kNsPerMs);

  // Advance simulated clock by 10 seconds from a helper thread after 2 ms real time;
  // a 10-second WaitForNs must finish in milliseconds rather than 10 real seconds.
  Mutex mu;
  CondVar cv;
  bool ready = false;

  std::thread ticker([&] {
    std::this_thread::sleep_for(std::chrono::milliseconds(3));
    g_fake_now_ns.store(12000ULL * kNsPerMs, std::memory_order_release);
    cv.NotifyAll();
  });

  WallTimer timer;
  {
    LockGuard<Mutex> lk(mu);
    EXPECT_FALSE(cv.WaitForNs(mu, 10000ULL * kNsPerMs, [&] { return ready; }));
  }
  ticker.join();
  EXPECT_LT(timer.ElapsedMs(), 500u);

  SetClockHook(nullptr);
  EXPECT_FALSE(HasClockHook());
}

TEST(UmxPalTest, MutexTryLockAndUniqueLock) {
  Mutex mu;
  EXPECT_TRUE(mu.TryLock());
  EXPECT_FALSE(mu.TryLock());
  mu.Unlock();

  UniqueLock<Mutex> ul(mu, /*defer_lock=*/true);
  EXPECT_FALSE(ul.OwnsLock());
  ul.Lock();
  EXPECT_TRUE(ul.OwnsLock());
  EXPECT_FALSE(mu.TryLock());
  ul.Unlock();
  EXPECT_FALSE(ul.OwnsLock());
  EXPECT_TRUE(mu.TryLock());
  mu.Unlock();
}

namespace {

bool RunCondVarWaitCase(uint32_t signal_delay_ms, uint32_t wait_timeout_ms,
                        uint64_t *elapsed_ms_out) {
  CondVar cv;
  Mutex mu;
  ThreadBarrier barrier(2);
  bool flag = false;

  std::thread setter([&] {
    barrier.Wait();
    std::this_thread::sleep_for(std::chrono::milliseconds(signal_delay_ms));
    {
      LockGuard<Mutex> lk(mu);
      flag = true;
    }
    cv.NotifyAll();
  });

  barrier.Wait();
  WallTimer timer;
  bool ok = false;
  {
    LockGuard<Mutex> lk(mu);
    ok = cv.WaitForNs(mu, static_cast<uint64_t>(wait_timeout_ms) * kNsPerMs,
                      [&] { return flag; });
  }
  if (elapsed_ms_out) {
    *elapsed_ms_out = timer.ElapsedMs();
  }
  setter.join();
  return ok;
}

}  // namespace

TEST(UmxPalTest, CondVarWaitForSignaledBeforeTimeout) {
  uint64_t elapsed_ms = 0;
  EXPECT_TRUE(RunCondVarWaitCase(15, 200, &elapsed_ms));
  EXPECT_GE(elapsed_ms, 10u);
  EXPECT_LE(elapsed_ms, 180u);
}

TEST(UmxPalTest, CondVarWaitForTimesOut) {
  uint64_t elapsed_ms = 0;
  EXPECT_FALSE(RunCondVarWaitCase(100, 15, &elapsed_ms));
  EXPECT_GE(elapsed_ms, 10u);
  EXPECT_LT(elapsed_ms, 95u);
}

TEST(UmxPalTest, CondVarSpuriousWakeupsDoNotExtendTotalDeadline) {
  CondVar cv;
  Mutex mu;
  bool flag = false;

  std::thread notifier([&] {
    for (int i = 0; i < 4; ++i) {
      std::this_thread::sleep_for(std::chrono::milliseconds(15));
      cv.NotifyOne();
    }
  });

  WallTimer timer;
  {
    LockGuard<Mutex> lk(mu);
    EXPECT_FALSE(cv.WaitForNs(mu, 55ULL * kNsPerMs, [&] { return flag; }));
  }
  const uint64_t elapsed_ms = timer.ElapsedMs();
  notifier.join();

  EXPECT_GE(elapsed_ms, 40u);
  EXPECT_LT(elapsed_ms, 150u);
}

TEST(UmxPalTest, CustomAllocatorAndOverAlignedAllocation) {
  ScopedAllocatorReset guard;
  g_custom_allocs.store(0);
  g_custom_frees.store(0);

  // Reject mismatched single-null hooks.
  EXPECT_FALSE(SetAllocator(&CountingAlloc, nullptr));
  EXPECT_FALSE(SetAllocator(nullptr, &CountingFree));
  ASSERT_TRUE(SetAllocator(&CountingAlloc, &CountingFree));

  EXPECT_EQ(Alloc(0), nullptr);
  EXPECT_EQ(AllocAligned(64, 0), nullptr);
  EXPECT_EQ(AllocAligned(64, 3), nullptr);  // non-power-of-two

  // Verify 64B, 128B, and 256B alignment guarantees.
  for (size_t align : {size_t{64}, size_t{128}, size_t{256}}) {
    void *p = AllocAligned(333, align);
    ASSERT_NE(p, nullptr);
    EXPECT_EQ(reinterpret_cast<uintptr_t>(p) % align, 0u);
    std::memset(p, 0xAB, 333);
    FreeAligned(p);
  }

  // Verify New<T> / Delete<T> for 128-byte over-aligned types and destructor tracking.
  static int dtor_calls = 0;
  dtor_calls = 0;
  struct alignas(128) CacheAlignedObj {
    uint64_t v;
    explicit CacheAlignedObj(uint64_t x) : v(x) {}
    ~CacheAlignedObj() { ++dtor_calls; }
  };

  auto *obj = New<CacheAlignedObj>(42ULL);
  ASSERT_NE(obj, nullptr);
  EXPECT_EQ(reinterpret_cast<uintptr_t>(obj) % 128u, 0u);
  EXPECT_EQ(obj->v, 42ULL);
  Delete(obj);
  EXPECT_EQ(dtor_calls, 1);

  EXPECT_EQ(g_custom_allocs.load(), 4u);
  EXPECT_EQ(g_custom_frees.load(), 4u);

  // Verify out-of-memory handling returns nullptr without crashing/throwing.
  g_fail_alloc.store(true, std::memory_order_release);
  EXPECT_EQ(New<CacheAlignedObj>(7ULL), nullptr);
}

TEST(UmxPalTest, ThreadStartJoinAndCurrentThreadId) {
  const uint64_t main_tid = CurrentThreadId();
  EXPECT_NE(main_tid, 0u);

  struct Ctx {
    uint64_t worker_tid{0u};
    int val{0};
  } ctx{};

  Thread t;
  EXPECT_FALSE(t.joinable());
  ASSERT_TRUE(t.Start(
      [](void *raw) {
        auto *c = static_cast<Ctx *>(raw);
        c->worker_tid = CurrentThreadId();
        c->val = 1234;
      },
      &ctx));
  EXPECT_TRUE(t.joinable());
  t.Join();
  EXPECT_FALSE(t.joinable());
  EXPECT_EQ(ctx.val, 1234);
  EXPECT_NE(ctx.worker_tid, 0u);
  EXPECT_NE(ctx.worker_tid, main_tid);
}
