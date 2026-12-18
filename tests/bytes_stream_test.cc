#include <gtest/gtest.h>
#include <uevent/uevent.h>
#include <uorb/async_dispatcher.h>
#include <uorb/bytes.h>
#include <uorb/event_loop.h>
#include <uorb/uorb.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

#include <uorb/topics/orb_test.h>

// Define test byte-stream topics (also verifies ORB_DECLARE_BYTES / ORB_DEFINE_BYTES).
ORB_DECLARE_BYTES(bytes_never_published);
ORB_DEFINE_BYTES(bytes_never_published, 64);

ORB_DECLARE_BYTES(bytes_basic_durable);
ORB_DEFINE_BYTES(bytes_basic_durable, 128);

ORB_DECLARE_BYTES(bytes_basic_volatile);
ORB_DEFINE_BYTES(bytes_basic_volatile, 128, ORB_DURABILITY_VOLATILE);

ORB_DECLARE_BYTES(bytes_unaligned_cap);
ORB_DEFINE_BYTES(bytes_unaligned_cap, 61, ORB_DURABILITY_DURABLE, 2);

ORB_DECLARE_BYTES(bytes_loan_shrink);
ORB_DEFINE_BYTES(bytes_loan_shrink, 64);

ORB_DECLARE_BYTES(bytes_wrap_evict);
ORB_DEFINE_BYTES(bytes_wrap_evict, 64);

ORB_DECLARE_BYTES(bytes_event_loop);
ORB_DEFINE_BYTES(bytes_event_loop, 256, ORB_DURABILITY_VOLATILE);

ORB_DECLARE_BYTES(bytes_async_disp);
ORB_DEFINE_BYTES(bytes_async_disp, 256, ORB_DURABILITY_VOLATILE);

ORB_DECLARE_BYTES(bytes_multi_inst);
ORB_DEFINE_BYTES(bytes_multi_inst, 96, ORB_DURABILITY_DURABLE, 2);

ORB_DECLARE_BYTES(bytes_stress_stream);
ORB_DEFINE_BYTES(bytes_stress_stream, 256, ORB_DURABILITY_VOLATILE);

namespace {

struct StressFrameHeader {
  uint32_t seq;
  uint32_t payload_bytes;
  uint32_t checksum;
};

uint32_t ComputeChecksum(uint32_t seq, const uint8_t *payload, uint32_t len) {
  uint32_t h = 2166136261u ^ seq;
  for (uint32_t i = 0; i < len; ++i) {
    h = (h ^ payload[i]) * 16777619u;
  }
  return h;
}

void DrainBytesSub(orb_sub_t sub) {
  uint8_t sink[512];
  size_t len = 0u;
  while (orb_sub_copy_bytes(sub, sink, sizeof(sink), &len) == ORB_OK) {
  }
}

}  // namespace

TEST(BytesStreamTest, MetadataCapacityAndTypeMismatchGuards) {
  ASSERT_TRUE(orb_meta_is_bytes(ORB_ID(bytes_basic_durable)));
  ASSERT_EQ(orb_meta_bytes_capacity(ORB_ID(bytes_basic_durable)), 128u);
  ASSERT_TRUE(orb_meta_is_bytes(ORB_ID(bytes_unaligned_cap)));
  // 61 rounds up to 64 (4-byte multiple).
  ASSERT_EQ(orb_meta_bytes_capacity(ORB_ID(bytes_unaligned_cap)), 64u);

  ASSERT_FALSE(orb_meta_is_bytes(ORB_ID(orb_test)));
  ASSERT_EQ(orb_meta_bytes_capacity(ORB_ID(orb_test)), 0u);

  // Never-published byte topic must always return NO_ENTRY.
  uint8_t empty_buf[16]{};
  size_t empty_len = 99u;
  ASSERT_EQ(orb_sub_copy_bytes_once(ORB_ID(bytes_never_published), empty_buf, sizeof(empty_buf),
                                    &empty_len),
            ORB_ERR_NO_ENTRY);
  orb_sub_t never_sub = ORB_SUB_INITIALIZER;
  ASSERT_EQ(orb_sub_create(&never_sub, ORB_ID(bytes_never_published)), ORB_OK);
  ASSERT_FALSE(orb_sub_check_update(never_sub));
  ASSERT_EQ(orb_sub_copy_bytes(never_sub, empty_buf, sizeof(empty_buf), &empty_len),
            ORB_ERR_NO_ENTRY);
  orb_sub_destroy(&never_sub);

  // Fixed-size APIs must reject bytes topics; bytes APIs must reject fixed topics.
  orb_pub_t bytes_pub = ORB_PUB_INITIALIZER;
  orb_sub_t bytes_sub = ORB_SUB_INITIALIZER;
  ASSERT_EQ(orb_pub_create(&bytes_pub, ORB_ID(bytes_basic_durable)), ORB_OK);
  ASSERT_EQ(orb_sub_create(&bytes_sub, ORB_ID(bytes_basic_durable)), ORB_OK);

  uint32_t dummy = 42u;
  ASSERT_EQ(orb_pub_publish(bytes_pub, &dummy), ORB_ERR_INVALID);
  ASSERT_EQ(orb_pub_publish_once(ORB_ID(bytes_basic_durable), &dummy), ORB_ERR_INVALID);
  ASSERT_EQ(orb_sub_copy(bytes_sub, &dummy), ORB_ERR_INVALID);
  ASSERT_EQ(orb_sub_copy_once(ORB_ID(bytes_basic_durable), &dummy), ORB_ERR_INVALID);

  orb_pub_t fixed_pub = ORB_PUB_INITIALIZER;
  orb_sub_t fixed_sub = ORB_SUB_INITIALIZER;
  ASSERT_EQ(orb_pub_create(&fixed_pub, ORB_ID(orb_test)), ORB_OK);
  ASSERT_EQ(orb_sub_create(&fixed_sub, ORB_ID(orb_test)), ORB_OK);

  orb_bytes_loan_t loan = ORB_BYTES_LOAN_INITIALIZER;
  size_t out_len = 0;
  ASSERT_EQ(orb_pub_publish_bytes(fixed_pub, &dummy, sizeof(dummy)), ORB_ERR_INVALID);
  ASSERT_EQ(orb_pub_publish_bytes_once(ORB_ID(orb_test), &dummy, sizeof(dummy)), ORB_ERR_INVALID);
  ASSERT_EQ(orb_pub_loan_bytes(fixed_pub, 8u, &loan), ORB_ERR_INVALID);
  ASSERT_EQ(orb_sub_copy_bytes(fixed_sub, &dummy, sizeof(dummy), &out_len), ORB_ERR_INVALID);
  ASSERT_EQ(orb_sub_copy_bytes_once(ORB_ID(orb_test), &dummy, sizeof(dummy), &out_len),
            ORB_ERR_INVALID);

  orb_sub_destroy(&fixed_sub);
  orb_pub_destroy(&fixed_pub);
  orb_sub_destroy(&bytes_sub);
  orb_pub_destroy(&bytes_pub);
}

TEST(BytesStreamTest, VariableLengthsZeroByteOversizeAndBufferTooSmall) {
  orb_pub_t pub = ORB_PUB_INITIALIZER;
  orb_sub_t sub = ORB_SUB_INITIALIZER;
  ASSERT_EQ(orb_pub_create(&pub, ORB_ID(bytes_basic_durable)), ORB_OK);
  ASSERT_EQ(orb_sub_create(&sub, ORB_ID(bytes_basic_durable)), ORB_OK);
  DrainBytesSub(sub);

  orb_status st_before{};
  ASSERT_EQ(orb_get_topic_status(ORB_ID(bytes_basic_durable), 0u, &st_before), ORB_OK);

  // Drained -> no unread frames.
  uint8_t buf[128]{};
  size_t out_len = 999;
  ASSERT_FALSE(orb_sub_check_update(sub));
  ASSERT_EQ(orb_sub_copy_bytes(sub, buf, sizeof(buf), &out_len), ORB_ERR_NO_ENTRY);

  // Reject payload > cap - 4 (128 - 4 = 124).
  ASSERT_EQ(orb_pub_publish_bytes(pub, buf, 125u), ORB_ERR_SIZE);
  ASSERT_EQ(orb_pub_publish_bytes(pub, nullptr, 4u), ORB_ERR_INVALID);

  // Valid 0-byte frame (data == nullptr allowed when len == 0).
  ASSERT_EQ(orb_pub_publish_bytes(pub, nullptr, 0u), ORB_OK);
  ASSERT_TRUE(orb_sub_check_update(sub));
  out_len = 77;
  ASSERT_EQ(orb_sub_copy_bytes(sub, nullptr, 0u, &out_len), ORB_OK);
  ASSERT_EQ(out_len, 0u);
  ASSERT_FALSE(orb_sub_check_update(sub));

  // Publish odd-length frames: 1, 5, 13 bytes.
  const std::string f1 = "A";
  const std::string f2 = "hello";
  const std::string f3 = "0123456789abc";
  ASSERT_EQ(orb_pub_publish_bytes(pub, f1.data(), f1.size()), ORB_OK);
  ASSERT_EQ(orb_pub_publish_bytes(pub, f2.data(), f2.size()), ORB_OK);
  ASSERT_EQ(orb_pub_publish_bytes(pub, f3.data(), f3.size()), ORB_OK);

  // Read f1.
  ASSERT_EQ(orb_sub_copy_bytes(sub, buf, sizeof(buf), &out_len), ORB_OK);
  ASSERT_EQ(out_len, f1.size());
  ASSERT_EQ(std::memcmp(buf, f1.data(), out_len), 0);

  // Buffer too small for f2: returns ORB_ERR_SIZE, sets *out_len, does NOT consume f2.
  out_len = 0;
  ASSERT_EQ(orb_sub_copy_bytes(sub, buf, 3u, &out_len), ORB_ERR_SIZE);
  ASSERT_EQ(out_len, f2.size());
  ASSERT_TRUE(orb_sub_check_update(sub));

  // Probe with NULL, 0 also reports required length without consuming.
  out_len = 0;
  ASSERT_EQ(orb_sub_copy_bytes(sub, nullptr, 0u, &out_len), ORB_ERR_SIZE);
  ASSERT_EQ(out_len, f2.size());

  // Retry with sufficient buffer succeeds and reads f2 then f3.
  ASSERT_EQ(orb_sub_copy_bytes(sub, buf, sizeof(buf), &out_len), ORB_OK);
  ASSERT_EQ(out_len, f2.size());
  ASSERT_EQ(std::memcmp(buf, f2.data(), out_len), 0);

  ASSERT_EQ(orb_sub_copy_bytes(sub, buf, sizeof(buf), &out_len), ORB_OK);
  ASSERT_EQ(out_len, f3.size());
  ASSERT_EQ(std::memcmp(buf, f3.data(), out_len), 0);

  // Max payload size (cap - 4 = 124 bytes) fits cleanly.
  std::vector<uint8_t> max_msg(124u);
  for (size_t i = 0; i < max_msg.size(); ++i) {
    max_msg[i] = static_cast<uint8_t>((i * 7u + 3u) & 0xFFu);
  }
  ASSERT_EQ(orb_pub_publish_bytes(pub, max_msg.data(), max_msg.size()), ORB_OK);
  ASSERT_EQ(orb_sub_copy_bytes(sub, buf, sizeof(buf), &out_len), ORB_OK);
  ASSERT_EQ(out_len, max_msg.size());
  ASSERT_EQ(std::memcmp(buf, max_msg.data(), out_len), 0);

  // Verify topic status introspection.
  orb_status st{};
  ASSERT_EQ(orb_get_topic_status(ORB_ID(bytes_basic_durable), 0u, &st), ORB_OK);
  ASSERT_EQ(st.queue_size, 128u);
  ASSERT_EQ(st.publisher_count, 1u);
  ASSERT_EQ(st.subscriber_count, 1u);
  ASSERT_EQ(st.latest_data_index, st_before.latest_data_index + 5u);

  orb_sub_destroy(&sub);
  orb_pub_destroy(&pub);
}

TEST(BytesStreamTest, LoanShrinkCancelBusyAndWraparound) {
  // 64 B ring: test shrink-on-send reclaims tail immediately so multiple shrunk loans fit!
  uorb::BytesPublication<uorb::msg::bytes_loan_shrink> pub;
  uorb::BytesSubscription<uorb::msg::bytes_loan_shrink> sub;
  ASSERT_TRUE(sub.Subscribe());
  DrainBytesSub(sub.handle());

  // Reset ring position to offset 0 via a full-cap frame followed by drain so the shrink test
  // is deterministic even across --gtest_repeat iterations.
  {
    uint8_t reset_buf[60]{};
    ASSERT_EQ(pub.Publish(reset_buf, sizeof(reset_buf)), ORB_OK);
    DrainBytesSub(sub.handle());
  }

  // 1) Reserve 48 B, write 4 B, send(4) -> consumes only 8 B (4B hdr + 4B payload).
  uorb::BytesLoan l1;
  ASSERT_EQ(pub.Loan(48u, &l1), ORB_OK);
  ASSERT_TRUE(static_cast<bool>(l1));
  ASSERT_EQ(l1.capacity(), 48u);

  // Concurrent publish/loan on same instance must return ORB_ERR_BUSY while loan is active.
  const char tmp[] = "busy";
  ASSERT_EQ(pub.Publish(tmp, 4u), ORB_ERR_BUSY);
  orb_bytes_loan_t raw_busy = ORB_BYTES_LOAN_INITIALIZER;
  ASSERT_EQ(orb_pub_loan_bytes(pub.handle(), 8u, &raw_busy), ORB_ERR_BUSY);

  // Over-length send must return ORB_ERR_SIZE and keep loan active.
  ASSERT_EQ(l1.Send(49u), ORB_ERR_SIZE);
  ASSERT_TRUE(static_cast<bool>(l1));

  std::memcpy(l1.data(), "ONE!", 4u);
  ASSERT_EQ(l1.Send(4u), ORB_OK);
  ASSERT_FALSE(static_cast<bool>(l1));

  // 2) Reserve 48 B again and Cancel via RAII destructor: must not publish or consume space.
  {
    uorb::BytesLoan l_cancel;
    ASSERT_EQ(pub.Loan(48u, &l_cancel), ORB_OK);
    std::memcpy(l_cancel.data(), "DROP", 4u);
  }  // ~BytesLoan cancels automatically.

  // 3) Reserve 48 B, write 4 B, send(4) -> total used is 8 + 8 = 16 B <= 64 B (l1 NOT evicted!).
  uorb::BytesLoan l2;
  ASSERT_EQ(pub.Loan(48u, &l2), ORB_OK);
  std::memcpy(l2.data(), "TWO!", 4u);
  ASSERT_EQ(l2.Send(4u), ORB_OK);

  // Both ONE! and TWO! must be intact in order.
  char out[64]{};
  size_t len = 0;
  ASSERT_EQ(sub.Copy(out, sizeof(out), &len), ORB_OK);
  ASSERT_EQ(len, 4u);
  ASSERT_EQ(std::memcmp(out, "ONE!", 4u), 0);

  ASSERT_EQ(sub.Copy(out, sizeof(out), &len), ORB_OK);
  ASSERT_EQ(len, 4u);
  ASSERT_EQ(std::memcmp(out, "TWO!", 4u), 0);
  ASSERT_EQ(sub.Copy(out, sizeof(out), &len), ORB_ERR_NO_ENTRY);

  // 4) Exercise BipBuffer wrap-around with SKIP and huge-frame fast-forward via Loan.
  for (uint32_t i = 0; i < 40u; ++i) {
    const size_t max_len = 12u + (i % 5u) * 11u;  // up to 56 B in 64 B ring
    const size_t actual_len = (i % 7u == 0u) ? 0u : (1u + (i * 5u) % max_len);
    uorb::BytesLoan ln;
    ASSERT_EQ(pub.Loan(max_len, &ln), ORB_OK);
    auto *p = static_cast<uint8_t *>(ln.data());
    for (size_t k = 0; k < actual_len; ++k) {
      p[k] = static_cast<uint8_t>((i + k) & 0xFFu);
    }
    ASSERT_EQ(ln.Send(actual_len), ORB_OK);

    ASSERT_EQ(sub.Copy(out, sizeof(out), &len), ORB_OK);
    ASSERT_EQ(len, actual_len);
    for (size_t k = 0; k < actual_len; ++k) {
      ASSERT_EQ(static_cast<uint8_t>(out[k]), static_cast<uint8_t>((i + k) & 0xFFu));
    }
  }
}

TEST(BytesStreamTest, SlowReaderAutoSkipsOverwrittenFrames) {
  // 64 B ring: publish 20 frames of 12 B (16 B stride each -> holds at most 4 frames).
  orb_pub_t pub = ORB_PUB_INITIALIZER;
  orb_sub_t sub = ORB_SUB_INITIALIZER;
  ASSERT_EQ(orb_pub_create(&pub, ORB_ID(bytes_wrap_evict)), ORB_OK);
  ASSERT_EQ(orb_sub_create(&sub, ORB_ID(bytes_wrap_evict)), ORB_OK);
  DrainBytesSub(sub);

  for (uint32_t i = 1u; i <= 20u; ++i) {
    uint32_t payload[3] = {i, i * 2u, i * 3u};
    ASSERT_EQ(orb_pub_publish_bytes(pub, payload, sizeof(payload)), ORB_OK);
  }

  // Slow subscriber should automatically jump to the oldest intact frames (17, 18, 19, 20).
  std::vector<uint32_t> seen;
  uint32_t out[3]{};
  size_t len = 0;
  while (orb_sub_copy_bytes(sub, out, sizeof(out), &len) == ORB_OK) {
    ASSERT_EQ(len, sizeof(out));
    ASSERT_EQ(out[1], out[0] * 2u);
    ASSERT_EQ(out[2], out[0] * 3u);
    seen.push_back(out[0]);
  }
  ASSERT_EQ(seen.size(), 4u);
  ASSERT_EQ(seen[0], 17u);
  ASSERT_EQ(seen[1], 18u);
  ASSERT_EQ(seen[2], 19u);
  ASSERT_EQ(seen[3], 20u);

  orb_sub_destroy(&sub);
  orb_pub_destroy(&pub);
}

TEST(BytesStreamTest, DurableVsVolatileAndOnceHelpersAndMultiInstance) {
  // Volatile: publishes before subscription are invisible, copy_bytes_once returns NO_ENTRY.
  const std::string pre = "before_sub";
  ASSERT_EQ(uorb::publish_bytes<uorb::msg::bytes_basic_volatile>(pre.data(), pre.size()), ORB_OK);
  char buf[64]{};
  size_t len = 0;
  ASSERT_EQ(uorb::copy_bytes<uorb::msg::bytes_basic_volatile>(buf, sizeof(buf), &len),
            ORB_ERR_NO_ENTRY);

  orb_sub_t vsub = ORB_SUB_INITIALIZER;
  ASSERT_EQ(orb_sub_create(&vsub, ORB_ID(bytes_basic_volatile)), ORB_OK);
  ASSERT_FALSE(orb_sub_check_update(vsub));
  ASSERT_EQ(orb_sub_copy_bytes(vsub, buf, sizeof(buf), &len), ORB_ERR_NO_ENTRY);

  const std::string post = "after_sub";
  ASSERT_EQ(uorb::publish_bytes<uorb::msg::bytes_basic_volatile>(post.data(), post.size()), ORB_OK);
  ASSERT_TRUE(orb_sub_check_update(vsub));
  ASSERT_EQ(orb_sub_copy_bytes(vsub, buf, sizeof(buf), &len), ORB_OK);
  ASSERT_EQ(len, post.size());
  ASSERT_EQ(std::memcmp(buf, post.data(), len), 0);
  orb_sub_destroy(&vsub);

  // Durable + multi-instance: late subscriber immediately sees latest frame on its instance.
  uorb::BytesPublicationMulti<uorb::msg::bytes_multi_inst> p0;
  uorb::BytesPublicationMulti<uorb::msg::bytes_multi_inst> p1;
  ASSERT_TRUE(p0.Advertise());
  ASSERT_TRUE(p1.Advertise());
  ASSERT_EQ(p0.instance(), 0u);
  ASSERT_EQ(p1.instance(), 1u);

  ASSERT_EQ(p0.Publish("inst0_old", 9u), ORB_OK);
  ASSERT_EQ(p0.Publish("inst0_new", 9u), ORB_OK);
  ASSERT_EQ(p1.Publish("inst1_val", 9u), ORB_OK);

  // copy_bytes_once reads latest from instance 0.
  ASSERT_EQ(uorb::copy_bytes<uorb::msg::bytes_multi_inst>(buf, sizeof(buf), &len), ORB_OK);
  ASSERT_EQ(len, 9u);
  ASSERT_EQ(std::memcmp(buf, "inst0_new", 9u), 0);

  uorb::BytesSubscription<uorb::msg::bytes_multi_inst> s0(0u);
  uorb::BytesSubscription<uorb::msg::bytes_multi_inst> s1(1u);
  ASSERT_TRUE(s0.Updated());
  ASSERT_TRUE(s1.Updated());
  ASSERT_TRUE(s0.Update(buf, sizeof(buf), &len));
  ASSERT_EQ(std::memcmp(buf, "inst0_new", 9u), 0);
  ASSERT_TRUE(s1.Update(buf, sizeof(buf), &len));
  ASSERT_EQ(std::memcmp(buf, "inst1_val", 9u), 0);
}

TEST(BytesStreamTest, EventLoopAndAsyncDispatcherSubscribeBytes) {
  // 1) EventLoop SubscribeBytes (kDrainAll) + custom allocator leak check.
  {
    uorb::EventLoop loop;
    ASSERT_TRUE(static_cast<bool>(loop));

    std::vector<std::string> received;
    auto tok = loop.SubscribeBytes<uorb::msg::bytes_event_loop>(
        [&](const void *data, size_t len) {
          received.emplace_back(static_cast<const char *>(data), len);
        },
        0u, uorb::ConsumePolicy::kDrainAll);
    ASSERT_NE(tok, uorb::EventLoop::kInvalidToken);

    uorb::BytesPublication<uorb::msg::bytes_event_loop> pub;
    ASSERT_EQ(pub.Publish("alpha", 5u), ORB_OK);
    ASSERT_EQ(pub.Publish("beta_2", 6u), ORB_OK);
    ASSERT_EQ(pub.Publish("", 0u), ORB_OK);

    ASSERT_GE(loop.RunOnce(100), 1);
    ASSERT_EQ(received.size(), 3u);
    ASSERT_EQ(received[0], "alpha");
    ASSERT_EQ(received[1], "beta_2");
    ASSERT_EQ(received[2], "");
    ASSERT_TRUE(loop.Unsubscribe(tok));
  }

  // 2) AsyncDispatcher SubscribeBytesScoped off publisher thread.
  {
    uorb::AsyncDispatcher disp;
    ASSERT_TRUE(disp.Start());

    std::atomic<int> count{0};
    std::atomic<size_t> total_bytes{0};
    auto scoped = disp.SubscribeBytesScoped<uorb::msg::bytes_async_disp>(
        [&](const void *data, size_t len) {
          ASSERT_TRUE(data != nullptr || len == 0u);
          total_bytes.fetch_add(len, std::memory_order_relaxed);
          count.fetch_add(1, std::memory_order_release);
        },
        0u, uorb::ConsumePolicy::kDrainAll);
    ASSERT_TRUE(static_cast<bool>(scoped));

    uorb::BytesPublication<uorb::msg::bytes_async_disp> pub;
    for (int i = 0; i < 10; ++i) {
      uorb::BytesLoan loan;
      ASSERT_EQ(pub.Loan(32u, &loan), ORB_OK);
      std::memset(loan.data(), 'x', static_cast<size_t>(i + 1));
      ASSERT_EQ(loan.Send(static_cast<size_t>(i + 1)), ORB_OK);
    }

    auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(1000);
    while (count.load(std::memory_order_acquire) < 10 &&
           std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    ASSERT_EQ(count.load(std::memory_order_acquire), 10);
    ASSERT_EQ(total_bytes.load(std::memory_order_relaxed), 55u);

    scoped.Reset();
    disp.Stop();
  }
}

TEST(BytesStreamTest, ConcurrentPublishLoanShrinkEvictionStress) {
  // Mix PublishBytes + LoanBytes/Send(shrink)/Cancel with continuous ring wraparound & eviction,
  // while 4 concurrent reader threads read and checksum every received frame (TSan/ASan/ARM64 stress).
  constexpr uint32_t kTotalPublishes = 4000u;
  constexpr int kReaders = 4;

  orb_pub_t pub = ORB_PUB_INITIALIZER;
  ASSERT_EQ(orb_pub_create(&pub, ORB_ID(bytes_stress_stream)), ORB_OK);

  std::atomic<bool> done{false};
  std::atomic<int> ready_readers{0};
  std::atomic<uint64_t> total_reads{0};
  std::vector<std::thread> readers;
  readers.reserve(kReaders);

  for (int r = 0; r < kReaders; ++r) {
    readers.emplace_back([&, r]() {
      orb_sub_t sub = ORB_SUB_INITIALIZER;
      ASSERT_EQ(orb_sub_create(&sub, ORB_ID(bytes_stress_stream)), ORB_OK);
      ready_readers.fetch_add(1, std::memory_order_release);
      uint8_t buf[256]{};
      uint32_t last_seq = 0u;
      uint64_t local_reads = 0u;

      while (!done.load(std::memory_order_acquire) || orb_sub_check_update(sub)) {
        size_t len = 0u;
        const orb_err err = orb_sub_copy_bytes(sub, buf, sizeof(buf), &len);
        if (err == ORB_ERR_NO_ENTRY) {
          std::this_thread::yield();
          continue;
        }
        ASSERT_EQ(err, ORB_OK);
        ASSERT_GE(len, sizeof(StressFrameHeader));
        StressFrameHeader hdr{};
        std::memcpy(&hdr, buf, sizeof(hdr));
        ASSERT_EQ(len, sizeof(StressFrameHeader) + hdr.payload_bytes);
        ASSERT_GT(hdr.seq, last_seq) << "Reader " << r << " observed non-monotonic seq";
        const uint32_t expected_cksum =
            ComputeChecksum(hdr.seq, buf + sizeof(StressFrameHeader), hdr.payload_bytes);
        ASSERT_EQ(hdr.checksum, expected_cksum) << "Reader " << r << " observed torn frame";
        last_seq = hdr.seq;
        ++local_reads;
      }
      total_reads.fetch_add(local_reads, std::memory_order_relaxed);
      orb_sub_destroy(&sub);
    });
  }

  while (ready_readers.load(std::memory_order_acquire) < kReaders) {
    std::this_thread::yield();
  }

  uint8_t staging[256]{};
  for (uint32_t seq = 1u; seq <= kTotalPublishes; ++seq) {
    const uint32_t payload_bytes = (seq * 17u) % 160u;  // variable sizes up to ~172 B in 256 B ring
    const uint32_t frame_bytes = static_cast<uint32_t>(sizeof(StressFrameHeader)) + payload_bytes;

    if ((seq % 5u) == 0u) {
      // Interleave a canceled loan occasionally.
      orb_bytes_loan_t canceled = ORB_BYTES_LOAN_INITIALIZER;
      ASSERT_EQ(orb_pub_loan_bytes(pub, 180u, &canceled), ORB_OK);
      std::memset(canceled.data, 0xEE, 16u);
      orb_pub_loan_cancel(&canceled);
    }

    if ((seq & 1u) == 0u) {
      // Loan with oversized reservation, write directly, and shrink on Send.
      orb_bytes_loan_t loan = ORB_BYTES_LOAN_INITIALIZER;
      const size_t reserve = static_cast<size_t>(frame_bytes) + ((seq % 3u) * 20u);
      const size_t clamped_reserve = (reserve <= 252u) ? reserve : 252u;
      ASSERT_EQ(orb_pub_loan_bytes(pub, clamped_reserve, &loan), ORB_OK);
      auto *dst = static_cast<uint8_t *>(loan.data);
      uint8_t *payload = dst + sizeof(StressFrameHeader);
      for (uint32_t i = 0; i < payload_bytes; ++i) {
        payload[i] = static_cast<uint8_t>((seq + i * 3u) & 0xFFu);
      }
      StressFrameHeader hdr{seq, payload_bytes, ComputeChecksum(seq, payload, payload_bytes)};
      std::memcpy(dst, &hdr, sizeof(hdr));
      ASSERT_EQ(orb_pub_loan_send(&loan, frame_bytes), ORB_OK);
    } else {
      // Regular copy PublishBytes.
      uint8_t *payload = staging + sizeof(StressFrameHeader);
      for (uint32_t i = 0; i < payload_bytes; ++i) {
        payload[i] = static_cast<uint8_t>((seq + i * 3u) & 0xFFu);
      }
      StressFrameHeader hdr{seq, payload_bytes, ComputeChecksum(seq, payload, payload_bytes)};
      std::memcpy(staging, &hdr, sizeof(hdr));
      ASSERT_EQ(orb_pub_publish_bytes(pub, staging, frame_bytes), ORB_OK);
    }
  }

  done.store(true, std::memory_order_release);
  for (auto &t : readers) {
    t.join();
  }
  ASSERT_GT(total_reads.load(std::memory_order_relaxed), 0u);
  orb_pub_destroy(&pub);
}
