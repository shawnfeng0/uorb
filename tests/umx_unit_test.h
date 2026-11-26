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

#pragma once

#include <gtest/gtest.h>
#include <unistd.h>
#include <umx_ev/umx_ev.h>
#include <umx/topics/umx_test.h>
#include <umx/topics/umx_test_large.h>
#include <umx/topics/umx_test_medium.h>
#include <umx/topics/umx_test_queue_poll.h>
#include <umx/topics/umx_test_volatile.h>
#include <umx/umx.h>

#include <cerrno>
#include <cmath>
#include <thread>

#include "device_master.h"
#include "device_node.h"

#define UMX_DEBUG(fmt, ...) printf("[DEBUG] " fmt "\n", ##__VA_ARGS__)
#define UMX_INFO(fmt, ...) printf("[INFO] " fmt "\n", ##__VA_ARGS__)
#define UMX_ERROR(fmt, ...) printf("[ERROR] " fmt "\n", ##__VA_ARGS__)

namespace UmxTest {
class UnitTest;
}

class UmxTest::UnitTest : public testing::Test {
 public:
  // Assist in testing the wrap-around situation
  static void set_generation(umx::DeviceNode &node, unsigned generation) {
    uint8_t *buf = node.buffer_.load(std::memory_order_acquire);
    if (buf != nullptr) {
      auto *seq_base = reinterpret_cast<std::atomic<uint32_t> *>(buf + node.seq_offset_);
      for (uint32_t offset = 0; offset < node.queue_size_; ++offset) {
        const uint32_t g = generation - node.queue_size_ + offset;
        seq_base[g & node.physical_mask_].store((g << 1u) + 2u, std::memory_order_release);
      }
    }
    node.generation_.store(generation, std::memory_order_release);
  }

  // White-box helpers for testing lock-free slot layout and single-core preemption
  static uint32_t physical_slots(const umx::DeviceNode &node) {
    return node.physical_slots_;
  }

  static void simulate_in_progress_write(umx::DeviceNode &node) {
    uint8_t *buf = node.buffer_.load(std::memory_order_acquire);
    ASSERT_NE(buf, nullptr);
    auto *seq_base = reinterpret_cast<std::atomic<uint32_t> *>(buf + node.seq_offset_);
    const uint32_t cur_gen = node.generation_.load(std::memory_order_acquire);
    const size_t slot = cur_gen & node.physical_mask_;
    seq_base[slot].store((cur_gen << 1u) + 1u, std::memory_order_release);
  }

  template <typename S>
  void latency_test(const umx_metadata *T);

  // Disallow copy
  UnitTest(const UmxTest::UnitTest & /*unused*/) = delete;
  void SetUp() override {}
  void TearDown() override {}
  void TestBody() override {}
  UnitTest() = default;
};

template <typename S>
void UmxTest::UnitTest::latency_test(const umx_metadata *T) {
  S pub_data{};
  pub_data.val = 308;
  pub_data.timestamp = umx_absolute_time_us();

  umx_pub_t pfd0 = UMX_PUB_INITIALIZER;
  umx_pub_create(&pfd0, T);
  ASSERT_NE(pfd0._handle, nullptr) << "umx_pub_create failed: " << errno;

  umx_pub_publish(pfd0, &pub_data);

  std::atomic<bool> pub_sub_test_passed{false};
  std::atomic<float> mean_latency{0.0f};

  /* test pub / sub latency */

  // Can'pub_data pass a pointer in args, must be a null terminated
  // array of strings because the strings are copied to
  // prevent access if the caller data goes out of scope
  std::thread pub_sub_latency_thread{[&]() {
    /* poll on test topic and output latency */
    float latency_integral = 0.0f;

    /* wakeup source(s) */
    umx_sub_t test_multi_sub = UMX_SUB_INITIALIZER;
    umx_sub_t test_multi_sub_medium = UMX_SUB_INITIALIZER;
    umx_sub_t test_multi_sub_large = UMX_SUB_INITIALIZER;
    umx_sub_create(&test_multi_sub, UMX_ID(umx_test));
    umx_sub_create(&test_multi_sub_medium, UMX_ID(umx_test_medium));
    umx_sub_create(&test_multi_sub_large, UMX_ID(umx_test_large));

    umx_test_large_s pub_data_large{};

    /* clear all ready flags */
    umx_sub_copy(test_multi_sub, &pub_data_large);
    umx_sub_copy(test_multi_sub_medium, &pub_data_large);
    umx_sub_copy(test_multi_sub_large, &pub_data_large);

    umx_ev_t poll = UMX_EV_INITIALIZER;
    umx_ev_create(&poll);
    umx_ev_source_t src1 = umx_sub_event_source(test_multi_sub);
    umx_ev_source_t src2 = umx_sub_event_source(test_multi_sub_medium);
    umx_ev_source_t src3 = umx_sub_event_source(test_multi_sub_large);
    umx_ev_add(&poll, &src1, 0);
    umx_ev_add(&poll, &src2, 0);
    umx_ev_add(&poll, &src3, 0);

    const unsigned max_runs = 1000;
    int current_value = pub_data_large.val;
    int num_missed = 0;

    // timings has to be on the heap to keep frame size below 2048 bytes
    auto *timings = new unsigned[max_runs]{};
    unsigned timing_min = 9999999, timing_max = 0;

    for (unsigned i = 0; i < max_runs; i++) {
      /* wait for up to 500ms for data */
      umx_ev_source_t ready[3] = {UMX_EV_SOURCE_INITIALIZER,
                                   UMX_EV_SOURCE_INITIALIZER,
                                   UMX_EV_SOURCE_INITIALIZER};
      int pret = umx_ev_loop(&poll, ready, 3, 500);

      for (int j = 0; j < pret; ++j) {
        if (ready[j]._handle == src1._handle) {
          umx_sub_copy(test_multi_sub, &pub_data_large);

        } else if (ready[j]._handle == src2._handle) {
          umx_sub_copy(test_multi_sub_medium, &pub_data_large);

        } else if (ready[j]._handle == src3._handle) {
          umx_sub_copy(test_multi_sub_large, &pub_data_large);
        }
      }

      if (pret < 0) {
        UMX_ERROR("poll error %d, %d", pret, errno);
        continue;
      }

      num_missed += pub_data_large.val - current_value - 1;
      current_value = pub_data_large.val;

      auto elt = (unsigned)umx_elapsed_time_us(pub_data_large.timestamp);
      latency_integral += elt;
      timings[i] = elt;

      if (elt > timing_max) {
        timing_max = elt;
      }

      if (elt < timing_min) {
        timing_min = elt;
      }
    }

    umx_ev_remove(&poll, &src1);
    umx_ev_remove(&poll, &src2);
    umx_ev_remove(&poll, &src3);
    umx_ev_destroy(&poll);

    umx_sub_destroy(&test_multi_sub);
    umx_sub_destroy(&test_multi_sub_medium);
    umx_sub_destroy(&test_multi_sub_large);

    float std_dev = 0.f;
    float mean = latency_integral / max_runs;

    for (unsigned i = 0; i < max_runs; i++) {
      float diff = (float)timings[i] - mean;
      std_dev += diff * diff;
    }

    delete[] timings;

    UMX_INFO("UMX version: %s", umx_version());
    UMX_INFO("mean:    %8.4f us", static_cast<double>(mean));
    UMX_INFO("std dev: %8.4f us",
             static_cast<double>(sqrtf(std_dev / (max_runs - 1))));
    UMX_INFO("min:     %3i us", timing_min);
    UMX_INFO("max:     %3i us", timing_max);
    UMX_INFO("missed topic updates: %i", num_missed);

    pub_sub_test_passed = true;

    mean_latency = static_cast<float>(latency_integral / max_runs);
  }};
  /* give the test task some data */
  while (!pub_sub_test_passed) {
    ++pub_data.val;
    pub_data.timestamp = umx_absolute_time_us();

    ASSERT_EQ(umx_pub_publish(pfd0, &pub_data), UMX_OK) << "mult. pub0 timing fail";

    /* simulate >800 Hz system operation */
    usleep(1000);
  }

  umx_pub_destroy(&pfd0);

  pub_sub_latency_thread.join();

  ASSERT_LT(mean_latency.load(), 200.0f);
}
