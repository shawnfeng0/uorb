//
// Created by shawnfeng on 23-5-13.
//
#include "uevent_base/condition_variable.h"

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <thread>

class Timer {
 public:
  Timer() { start_ = std::chrono::steady_clock::now(); }
  ~Timer() = default;

  template <typename T>
  uint64_t elapsed() {
    auto now = std::chrono::steady_clock::now();
    return static_cast<uint64_t>(std::chrono::duration_cast<T>(now - start_).count());
  }
  uint64_t elapsed_us() { return elapsed<std::chrono::microseconds>(); }
  uint64_t elapsed_ms() { return elapsed<std::chrono::milliseconds>(); }

 private:
  std::chrono::time_point<std::chrono::steady_clock> start_;
};

class ThreadBarrier {
 public:
  explicit ThreadBarrier(int num_threads) : num_threads_(num_threads) {}
  ThreadBarrier(const ThreadBarrier &) = delete;
  ThreadBarrier &operator=(const ThreadBarrier &) = delete;

  void wait() {
    uevent::base::LockGuard<uevent::base::Mutex> lock(mutex_);
    if (--num_threads_ == 0) {
      cv_.notify_all();
    } else {
      cv_.wait(mutex_, [&]() { return num_threads_ == 0; });
    }
  }

 private:
  uevent::base::Mutex mutex_;
  uevent::base::ConditionVariable cv_;
  int num_threads_;
};

TEST(ConditionVariableTest, get_time) {
  for (int ms = 0; ms < 100000; ms++) {
    using namespace uevent::base;
    auto now = ConditionVariable::get_now();
    auto now_us = (uint64_t)now.tv_sec * 1000000 + now.tv_nsec / 1000;
    auto after = ConditionVariable::timespec_add_ms(now, ms);
    auto after_us = (uint64_t)after.tv_sec * 1000000 + after.tv_nsec / 1000;
    EXPECT_EQ(after_us, now_us + ms * 1000);
  }
}

bool wait_for_case(int set_timeout_ms, int wait_timeout_ms, uint64_t *actual_waiting_time) {
  using namespace uevent::base;
  ConditionVariable condition_variable;
  Mutex mutex;
  ConditionVariable start_cv;
  Mutex start_mutex;
  bool setter_ready = false;
  bool go = false;
  bool waiter_done = false;
  bool flag = false;

  std::thread setter([&]() {
    {
      LockGuard<> lock(start_mutex);
      setter_ready = true;
      start_cv.notify_one();
      start_cv.wait(start_mutex, [&]() { return go; });
      if (start_cv.wait_for(start_mutex, set_timeout_ms, [&]() { return waiter_done; })) {
        return;
      }
    }
    {
      LockGuard<> lock(mutex);
      flag = true;
    }
    condition_variable.notify_all();
  });

  // Wait for setter thread to be running before starting the measurement timer,
  // then release setter only after timer starts so setter cannot outrun timer.
  {
    LockGuard<> lock(start_mutex);
    start_cv.wait(start_mutex, [&]() { return setter_ready; });
  }
  Timer timer;
  {
    LockGuard<> lock(start_mutex);
    go = true;
    start_cv.notify_one();
  }
  bool ret;
  {
    LockGuard<> lock(mutex);
    ret = condition_variable.wait_for(mutex, wait_timeout_ms, [&]() { return flag; });
  }
  if (actual_waiting_time) *actual_waiting_time = timer.elapsed_ms();
  {
    LockGuard<> lock(start_mutex);
    waiter_done = true;
    start_cv.notify_one();
  }
  setter.join();
  return ret;
}

TEST(ConditionVariableTest, wait_for) {
  {
    uint64_t actual_waiting_time = 0;
    ASSERT_TRUE(wait_for_case(10, 500, &actual_waiting_time));
    ASSERT_GE(actual_waiting_time, 8ULL);
    ASSERT_LE(actual_waiting_time, 500ULL);
  }
  {
    uint64_t actual_waiting_time = 0;
    ASSERT_TRUE(wait_for_case(50, 500, &actual_waiting_time));
    ASSERT_GE(actual_waiting_time, 45ULL);
    ASSERT_LE(actual_waiting_time, 500ULL);
  }
}

TEST(ConditionVariableTest, wait_for_timeout) {
  {
    uint64_t actual_waiting_time = 0;
    ASSERT_FALSE(wait_for_case(400, 20, &actual_waiting_time));
    ASSERT_GE(actual_waiting_time, 15ULL);
    ASSERT_LE(actual_waiting_time, 350ULL);
  }
}

TEST(ConditionVariableTest, wait_for_predicate_total_timeout_not_extended) {
  using namespace uevent::base;

  ConditionVariable cv;
  Mutex mutex;
  bool flag = false;
  std::atomic<bool> stop{false};

  // Repeated spurious notifies every 20 ms would extend a naive reset-on-wake wait
  // to >= 8 * 20 + 60 = 220 ms; a fixed deadline must time out around 60 ms.
  std::thread notifier([&]() {
    for (int i = 0; i < 8 && !stop.load(std::memory_order_acquire); ++i) {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
      cv.notify_one();
    }
  });

  Timer timer;
  {
    LockGuard<> lock(mutex);
    ASSERT_FALSE(cv.wait_for(mutex, 60, [&]() { return flag; }));
  }
  const auto elapsed_ms = timer.elapsed_ms();
  stop.store(true, std::memory_order_release);

  notifier.join();

  ASSERT_GE(elapsed_ms, 45ULL);
  ASSERT_LT(elapsed_ms, 210ULL);
}

TEST(ConditionVariableTest, wait_until_ns_wakeup_timeout_and_spurious) {
  using namespace uevent::base;

  // 1) Already-expired deadline returns false immediately when predicate is false,
  //    and returns true immediately when predicate is already true.
  {
    ConditionVariable cv;
    Mutex mutex;
    bool flag = false;
    const uint64_t past = ConditionVariable::now_ns();
    Timer timer;
    {
      LockGuard<> lock(mutex);
      ASSERT_FALSE(cv.wait_until_ns(mutex, past, [&]() { return flag; }));
    }
    ASSERT_LT(timer.elapsed_ms(), 100ULL);

    flag = true;
    {
      LockGuard<> lock(mutex);
      ASSERT_TRUE(cv.wait_until_ns(mutex, past, [&]() { return flag; }));
    }
  }

  // 2) Early wakeup before deadline returns true well ahead of timeout.
  {
    ConditionVariable cv;
    Mutex mutex;
    ThreadBarrier barrier(2);
    bool flag = false;

    std::thread waker([&]() {
      barrier.wait();
      std::this_thread::sleep_for(std::chrono::milliseconds(15));
      {
        LockGuard<> lock(mutex);
        flag = true;
      }
      cv.notify_one();
    });

    barrier.wait();
    const uint64_t deadline = ConditionVariable::add_ms_ns(ConditionVariable::now_ns(), 500u);
    Timer timer;
    bool ret = false;
    {
      LockGuard<> lock(mutex);
      ret = cv.wait_until_ns(mutex, deadline, [&]() { return flag; });
    }
    const uint64_t elapsed = timer.elapsed_ms();
    waker.join();
    ASSERT_TRUE(ret);
    ASSERT_LT(elapsed, 400ULL);
  }

  // 3) Unsatisfied predicate times out at deadline and spurious notify_one does not extend it.
  {
    ConditionVariable cv;
    Mutex mutex;
    ThreadBarrier barrier(2);
    bool flag = false;
    std::atomic<bool> stop{false};

    std::thread spurious_notifier([&]() {
      barrier.wait();
      for (int i = 0; i < 10 && !stop.load(std::memory_order_acquire); ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        cv.notify_one();
      }
    });

    barrier.wait();
    const uint64_t deadline = ConditionVariable::add_ms_ns(ConditionVariable::now_ns(), 60u);
    Timer timer;
    bool ret = true;
    {
      LockGuard<> lock(mutex);
      ret = cv.wait_until_ns(mutex, deadline, [&]() { return flag; });
    }
    const uint64_t elapsed = timer.elapsed_ms();
    stop.store(true, std::memory_order_release);
    spurious_notifier.join();
    ASSERT_FALSE(ret);
    ASSERT_GE(elapsed, 45ULL);
    ASSERT_LT(elapsed, 240ULL);
  }
}

TEST(ConditionVariableTest, wait_until_ns_far_future_chunked) {
  using namespace uevent::base;

  // Deadlines > 24h (and UINT64_MAX) must chunk safely without time_t overflow or EINVAL,
  // and wake immediately when notified.
  const uint64_t deadlines[2] = {
      ConditionVariable::now_ns() + 48ULL * 3600ULL * ConditionVariable::kNSecPerSec,
      UINT64_MAX,
  };

  for (int idx = 0; idx < 2; ++idx) {
    ConditionVariable cv;
    Mutex mutex;
    ThreadBarrier barrier(2);
    bool flag = false;

    std::thread waker([&]() {
      barrier.wait();
      std::this_thread::sleep_for(std::chrono::milliseconds(15));
      {
        LockGuard<> lock(mutex);
        flag = true;
      }
      cv.notify_one();
    });

    barrier.wait();
    Timer timer;
    bool ret = false;
    {
      LockGuard<> lock(mutex);
      ret = cv.wait_until_ns(mutex, deadlines[idx], [&]() { return flag; });
    }
    const uint64_t elapsed = timer.elapsed_ms();
    waker.join();
    ASSERT_TRUE(ret);
    ASSERT_LT(elapsed, 400ULL);
  }
}

