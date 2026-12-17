//
// Created by shawnfeng on 23-5-13.
//
#include "uevent_base/condition_variable.h"

#include <gtest/gtest.h>

#include <chrono>
#include <thread>

class Timer {
 public:
  Timer() { start_ = std::chrono::high_resolution_clock::now(); }
  ~Timer() = default;

  template <typename T>
  uint64_t elapsed() {
    auto now = std::chrono::high_resolution_clock::now();
    return std::chrono::duration_cast<T>(now - start_).count();
  }
  uint64_t elapsed_us() { return elapsed<std::chrono::microseconds>(); }
  uint64_t elapsed_ms() { return elapsed<std::chrono::milliseconds>(); }

 private:
  std::chrono::time_point<std::chrono::high_resolution_clock> start_;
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
  ThreadBarrier barrier(2);
  bool flag = false;
  std::thread setter([&]() {
    barrier.wait();
    std::this_thread::sleep_for(std::chrono::milliseconds(set_timeout_ms));
    {
      LockGuard<> lock(mutex);
      flag = true;
    }
    condition_variable.notify_all();
  });
  barrier.wait();
  Timer timer;
  bool ret;
  {
    LockGuard<> lock(mutex);
    ret = condition_variable.wait_for(mutex, wait_timeout_ms, [&]() { return flag; });
  }
  if (actual_waiting_time) *actual_waiting_time = timer.elapsed_ms();
  setter.join();
  return ret;
}

TEST(ConditionVariableTest, wait_for) {
  {
    uint64_t actual_waiting_time;
    EXPECT_TRUE(wait_for_case(10, 100, &actual_waiting_time));
    EXPECT_GE(actual_waiting_time, 10);
    EXPECT_LE(actual_waiting_time, 100);
  }
  {
    uint64_t actual_waiting_time;
    EXPECT_TRUE(wait_for_case(50, 500, &actual_waiting_time));
    EXPECT_GE(actual_waiting_time, 50);
    EXPECT_LE(actual_waiting_time, 500);
  }
}

TEST(ConditionVariableTest, wait_for_timeout) {
  {
    uint64_t actual_waiting_time;
    EXPECT_FALSE(wait_for_case(100, 10, &actual_waiting_time));
    EXPECT_GE(actual_waiting_time, 10);
    EXPECT_LE(actual_waiting_time, 100);
  }
}

TEST(ConditionVariableTest, wait_for_predicate_total_timeout_not_extended) {
  using namespace uevent::base;

  ConditionVariable cv;
  Mutex mutex;
  bool flag = false;

  std::thread notifier([&]() {
    for (int i = 0; i < 4; ++i) {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
      cv.notify_one();
    }
  });

  Timer timer;
  {
    LockGuard<> lock(mutex);
    EXPECT_FALSE(cv.wait_for(mutex, 60, [&]() { return flag; }));
  }
  const auto elapsed_ms = timer.elapsed_ms();

  notifier.join();

  EXPECT_GE(elapsed_ms, 45UL);
  EXPECT_LT(elapsed_ms, 120UL);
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
    ASSERT_LT(timer.elapsed_ms(), 20ULL);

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
    ASSERT_LT(elapsed, 250ULL);
  }

  // 3) Unsatisfied predicate times out at deadline and spurious notify_one does not extend it.
  {
    ConditionVariable cv;
    Mutex mutex;
    ThreadBarrier barrier(2);
    bool flag = false;

    std::thread spurious_notifier([&]() {
      barrier.wait();
      for (int i = 0; i < 4; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
        cv.notify_one();
      }
    });

    barrier.wait();
    const uint64_t deadline = ConditionVariable::add_ms_ns(ConditionVariable::now_ns(), 55u);
    Timer timer;
    bool ret = true;
    {
      LockGuard<> lock(mutex);
      ret = cv.wait_until_ns(mutex, deadline, [&]() { return flag; });
    }
    const uint64_t elapsed = timer.elapsed_ms();
    spurious_notifier.join();
    ASSERT_FALSE(ret);
    ASSERT_GE(elapsed, 40ULL);
    ASSERT_LT(elapsed, 150ULL);
  }
}

