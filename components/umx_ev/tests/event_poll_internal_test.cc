#include <gtest/gtest.h>
#include <umx_ev/umx_ev.h>
#include <umx_pal/pal.h>

#include <atomic>
#include <chrono>
#include <thread>
#include <vector>

#include "event_poll.h"

namespace {

// Lightweight in-memory EventSource double replacing legacy uORB subscriber in
// EventPoll internal white-box tests.
class FlagEventSource final : public umx::ev::EventSource {
 public:
  bool is_owned_by_umx_ev() const override { return false; }

  bool is_ready() const override {
    return ready_.load(std::memory_order_acquire);
  }

  void Signal() {
    ready_.store(true, std::memory_order_release);
    notify_waiters();
  }

  void Consume() { ready_.store(false, std::memory_order_release); }

 private:
  std::atomic<bool> ready_{false};
};

std::atomic<uint64_t> g_sim_clock_ns{0};
uint64_t ReadSimClock() { return g_sim_clock_ns.load(std::memory_order_acquire); }

struct ScopedClockReset {
  ~ScopedClockReset() { umx::pal::SetClockHook(nullptr); }
};

std::atomic<size_t> g_ev_allocs{0};
std::atomic<size_t> g_ev_frees{0};
std::atomic<bool> g_ev_oom{false};

void *EvTestAlloc(size_t sz) {
  if (g_ev_oom.load(std::memory_order_acquire)) return nullptr;
  g_ev_allocs.fetch_add(1, std::memory_order_relaxed);
  return ::malloc(sz);
}

void EvTestFree(void *p) {
  if (p) {
    g_ev_frees.fetch_add(1, std::memory_order_relaxed);
    ::free(p);
  }
}

struct ScopedAllocReset {
  ~ScopedAllocReset() {
    g_ev_oom.store(false, std::memory_order_release);
    umx::pal::SetAllocator(nullptr, nullptr);
  }
};

}  // namespace

TEST(EventPollInternalTest, WaitZeroReturnsZeroWhenNoReadyData) {
  FlagEventSource es;
  umx::ev::EventPoll poll;
  ASSERT_EQ(poll.Add(es), UMX_EV_OK);

  umx::ev::EventSource *ready[1] = {nullptr};
  EXPECT_EQ(poll.Wait(ready, 1, 0), 0);
  ASSERT_EQ(poll.Remove(es), UMX_EV_OK);
}

TEST(EventPollInternalTest, WaitZeroReturnsReadySourceWhenSignaled) {
  FlagEventSource es;
  umx::ev::EventPoll poll;
  ASSERT_EQ(poll.Add(es), UMX_EV_OK);

  es.Signal();

  umx::ev::EventSource *ready[1] = {nullptr};
  ASSERT_EQ(poll.Wait(ready, 1, 0), 1);
  EXPECT_EQ(ready[0], &es);
  es.Consume();
  EXPECT_EQ(poll.Wait(ready, 1, 0), 0);

  ASSERT_EQ(poll.Remove(es), UMX_EV_OK);
}

TEST(EventPollInternalTest, WaitReturnsMultipleReadySourcesAndTruncatesToCapacity) {
  FlagEventSource es1, es2;
  umx::ev::EventPoll poll;
  ASSERT_EQ(poll.Add(es1), UMX_EV_OK);
  ASSERT_EQ(poll.Add(es2), UMX_EV_OK);

  es1.Signal();
  es2.Signal();

  umx::ev::EventSource *first[1] = {nullptr};
  ASSERT_EQ(poll.Wait(first, 1, 0), 1);
  ASSERT_TRUE(first[0] == &es1 || first[0] == &es2);
  static_cast<FlagEventSource *>(first[0])->Consume();

  umx::ev::EventSource *second[1] = {nullptr};
  ASSERT_EQ(poll.Wait(second, 1, 0), 1);
  EXPECT_NE(second[0], first[0]);
  static_cast<FlagEventSource *>(second[0])->Consume();

  ASSERT_EQ(poll.Remove(es1), UMX_EV_OK);
  ASSERT_EQ(poll.Remove(es2), UMX_EV_OK);
}

TEST(EventPollInternalTest, WaitAfterStopReturnsCanceledOnce) {
  FlagEventSource es;
  umx::ev::EventPoll poll;
  ASSERT_EQ(poll.Add(es), UMX_EV_OK);

  poll.Stop();
  poll.Stop();  // idempotent

  umx::ev::EventSource *ready[1] = {nullptr};
  EXPECT_EQ(poll.Wait(ready, 1, 0), UMX_EV_ERR_CANCELED);
  EXPECT_EQ(poll.Wait(ready, 1, 0), 0);

  ASSERT_EQ(poll.Remove(es), UMX_EV_OK);
}

TEST(EventPollInternalTest, WaitInterruptedByStopReturnsCanceled) {
  FlagEventSource es;
  umx::ev::EventPoll poll;
  ASSERT_EQ(poll.Add(es), UMX_EV_OK);

  std::atomic<int> wait_result{0};
  std::thread waiter([&] {
    umx::ev::EventSource *ready[1] = {nullptr};
    wait_result = poll.Wait(ready, 1, -1);
  });

  std::this_thread::sleep_for(std::chrono::milliseconds(20));
  poll.Stop();
  waiter.join();

  EXPECT_EQ(wait_result.load(), UMX_EV_ERR_CANCELED);
  ASSERT_EQ(poll.Remove(es), UMX_EV_OK);
}

TEST(EventPollInternalTest, AddIdempotentAndCrossPollRemoveRejected) {
  FlagEventSource es;
  umx::ev::EventPoll owner_poll;
  umx::ev::EventPoll other_poll;

  ASSERT_EQ(owner_poll.Add(es), UMX_EV_OK);
  EXPECT_EQ(owner_poll.Add(es), UMX_EV_OK);
  EXPECT_EQ(other_poll.Remove(es), UMX_EV_ERR_BUSY);
  ASSERT_EQ(owner_poll.Remove(es), UMX_EV_OK);
  EXPECT_EQ(owner_poll.Remove(es), UMX_EV_ERR_INVALID);
}

TEST(EventPollInternalTest, InvalidWaitArgumentsRejected) {
  umx::ev::EventPoll poll;
  umx::ev::EventSource *ready[1] = {nullptr};
  EXPECT_EQ(poll.Wait(ready, 0, 0), UMX_EV_ERR_INVALID);
  EXPECT_EQ(poll.Wait(ready, -1, 0), UMX_EV_ERR_INVALID);
  EXPECT_EQ(poll.Wait(nullptr, 1, 0), UMX_EV_ERR_INVALID);
}

TEST(EventPollInternalTest, AddRemovePressureWithConcurrentSignaler) {
  FlagEventSource es;
  std::atomic<bool> running{true};
  std::thread signaler([&] {
    while (running.load(std::memory_order_relaxed)) {
      es.Signal();
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  });

  umx::ev::EventPoll poll;
  umx::ev::EventSource *ready[1] = {nullptr};
  for (int i = 0; i < 200; ++i) {
    ASSERT_EQ(poll.Add(es), UMX_EV_OK);
    const int n = poll.Wait(ready, 1, 10);
    ASSERT_GE(n, 0);
    if (n > 0) es.Consume();
    ASSERT_EQ(poll.Remove(es), UMX_EV_OK);
  }

  running.store(false, std::memory_order_relaxed);
  signaler.join();
}

TEST(EventPollInternalTest, ManySourcesAllReadyAndStarvationFree) {
  constexpr int kN = 30;
  FlagEventSource sources[kN];
  umx::ev::EventPoll poll;

  for (int i = 0; i < kN; ++i) {
    ASSERT_EQ(poll.Add(sources[i]), UMX_EV_OK);
  }
  for (int i = 0; i < kN; ++i) {
    sources[i].Signal();
  }

  umx::ev::EventSource *ready[kN] = {};
  EXPECT_EQ(poll.Wait(ready, kN, 100), kN);
  for (int i = 0; i < kN; ++i) {
    sources[i].Consume();
  }
  EXPECT_EQ(poll.Wait(ready, kN, 0), 0);

  for (int i = 0; i < kN; ++i) {
    ASSERT_EQ(poll.Remove(sources[i]), UMX_EV_OK);
  }
}

TEST(EventPollInternalTest, DeterministicPeriodicTimerViaSimClockHook) {
  ScopedClockReset guard;
  g_sim_clock_ns.store(100ULL * umx::pal::kNsPerMs, std::memory_order_release);
  umx::pal::SetClockHook(&ReadSimClock);

  umx_ev_t ev = UMX_EV_INITIALIZER;
  umx_ev_source_t timer_src = UMX_EV_SOURCE_INITIALIZER;
  ASSERT_EQ(umx_ev_create(&ev), UMX_EV_OK);
  // 5-second periodic timer tested deterministically in microseconds!
  ASSERT_EQ(umx_ev_timer_source_create(&timer_src, 5000, /*periodic=*/true), UMX_EV_OK);
  ASSERT_EQ(umx_ev_add(&ev, &timer_src, 0), UMX_EV_OK);

  umx_ev_source_t ready[1] = {};
  EXPECT_EQ(umx_ev_loop(&ev, ready, 1, 0), 0);

  // Advance simulated clock to +5000 ms -> fires once.
  g_sim_clock_ns.store(5100ULL * umx::pal::kNsPerMs, std::memory_order_release);
  EXPECT_EQ(umx_ev_loop(&ev, ready, 1, 0), 1);
  EXPECT_EQ(ready[0]._handle, timer_src._handle);
  EXPECT_EQ(umx_ev_loop(&ev, ready, 1, 0), 0);

  // Advance simulated clock to +10000 ms -> fires second period cleanly.
  g_sim_clock_ns.store(10100ULL * umx::pal::kNsPerMs, std::memory_order_release);
  EXPECT_EQ(umx_ev_loop(&ev, ready, 1, 0), 1);

  ASSERT_EQ(umx_ev_remove(&ev, &timer_src), UMX_EV_OK);
  umx_ev_source_destroy(&timer_src);
  umx_ev_destroy(&ev);
}

TEST(EventPollInternalTest, UmxEvRespectsCustomPalAllocatorAndOom) {
  ScopedAllocReset guard;
  g_ev_allocs.store(0);
  g_ev_frees.store(0);
  ASSERT_TRUE(umx::pal::SetAllocator(&EvTestAlloc, &EvTestFree));

  umx_ev_t ev = UMX_EV_INITIALIZER;
  umx_ev_source_t manual = UMX_EV_SOURCE_INITIALIZER;
  ASSERT_EQ(umx_ev_create(&ev), UMX_EV_OK);
  ASSERT_EQ(umx_ev_manual_source_create(&manual), UMX_EV_OK);
  EXPECT_EQ(g_ev_allocs.load(), 2u);

  umx_ev_source_destroy(&manual);
  umx_ev_destroy(&ev);
  EXPECT_EQ(g_ev_frees.load(), 2u);

  // Simulated OOM cleanly returns UMX_EV_ERR_NO_MEM.
  g_ev_oom.store(true, std::memory_order_release);
  EXPECT_EQ(umx_ev_create(&ev), UMX_EV_ERR_NO_MEM);
  EXPECT_EQ(umx_ev_manual_source_create(&manual), UMX_EV_ERR_NO_MEM);
}
