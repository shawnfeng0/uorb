/**
 * @file umx_rtos_smoke.cc
 * Hardware-emulated RTOS POSIX verification suite for Zephyr & Apache NuttX
 * running on ARM Cortex-M3 (64 KB SRAM) under QEMU.
 *
 * Strictly C++14 with -fno-exceptions -fno-rtti.
 */

#include <umx/event_loop.h>
#include <umx/frame_pool.h>
#include <umx/inline_ring.h>
#include <umx/node.h>
#include <umx/region.h>
#include <umx/spsc_byte_ring.h>
#include <umx/topic.h>
#include <umx/umx_c.h>
#include <umx/wake.h>
#include <umx/zero_copy_ring.h>
#include <umx/types.h>
#include <umx_ev/umx_ev.h>
#include <umx_link/bridge.h>
#include <umx_link/codec.h>
#include <umx_link/transport.h>
#include <umx_pal/pal.h>
#include <umx_wq/sub_work_item.h>
#include <umx_wq/work_queue.h>

#include <atomic>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <pthread.h>

namespace {

void QemuExit(int code) {
  (void)code;
  // ARMv7-M AIRCR SYSRESETREQ cleanly terminates QEMU when invoked with -no-reboot.
  *reinterpret_cast<volatile uint32_t *>(0xE000ED0Cu) = 0x05FA0004u;
  for (;;) {
  }
}

#define UMX_RTOS_CHECK(cond)                                             \
  do {                                                                   \
    if (!(cond)) {                                                       \
      std::printf("[FAIL] line %d: %s\n", __LINE__, #cond);              \
      std::fflush(stdout);                                               \
      QemuExit(1);                                                       \
    }                                                                    \
  } while (0)

std::atomic<uint32_t> g_sim_ms{0};
uint64_t ReadSimNs() {
  return static_cast<uint64_t>(g_sim_ms.load(std::memory_order_acquire)) *
         umx::pal::kNsPerMs;
}

std::atomic<uint32_t> g_alloc_cnt{0};
std::atomic<uint32_t> g_free_cnt{0};

void *RtosCountingAlloc(size_t sz) {
  g_alloc_cnt.fetch_add(1, std::memory_order_relaxed);
  return std::malloc(sz);
}

void RtosCountingFree(void *p) {
  if (p) {
    g_free_cnt.fetch_add(1, std::memory_order_relaxed);
    std::free(p);
  }
}

// 1. Monotonic clock + sim-time hook
void TestClock() {
  using namespace umx::pal;
  const uint64_t t0 = MonotonicTimeNs();
  for (volatile int i = 0; i < 5000; ++i) {
    CpuRelax();
  }
  ThreadYield();
  const uint64_t t1 = MonotonicTimeNs();
  UMX_RTOS_CHECK(t1 >= t0);

  g_sim_ms.store(777u, std::memory_order_release);
  SetClockHook(&ReadSimNs);
  UMX_RTOS_CHECK(HasClockHook());
  UMX_RTOS_CHECK(MonotonicTimeNs() == 777ULL * kNsPerMs);
  SetClockHook(nullptr);
  UMX_RTOS_CHECK(!HasClockHook());
  std::printf("[PASS] 1/12 umx_pal clock & sim-time hook (kCacheLineSize=%u)\n",
              static_cast<unsigned>(kCacheLineSize));
}

// 2. Mutex & CondVar across real RTOS pthreads
struct CvWorkerCtx {
  umx::pal::Mutex mu;
  umx::pal::CondVar cv;
  bool started{false};
  bool ready{false};
};

void *CvSignalerEntry(void *arg) {
  auto *ctx = static_cast<CvWorkerCtx *>(arg);
  {
    umx::pal::LockGuard<umx::pal::Mutex> lk(ctx->mu);
    ctx->started = true;
    ctx->cv.NotifyAll();
  }
  // Busy/yield delay ~10 ms using monotonic clock
  const uint64_t start = umx::pal::MonotonicTimeNs();
  while (umx::pal::MonotonicTimeNs() - start < 10ULL * umx::pal::kNsPerMs) {
    umx::pal::ThreadYield();
  }
  {
    umx::pal::LockGuard<umx::pal::Mutex> lk(ctx->mu);
    ctx->ready = true;
  }
  ctx->cv.NotifyOne();
  return nullptr;
}

void TestMutexAndCondVar() {
  using namespace umx::pal;
  CvWorkerCtx ctx;

  // Verify timeout on un-signaled CondVar
  {
    LockGuard<Mutex> lk(ctx.mu);
    const uint64_t t0 = MonotonicTimeNs();
    const bool ok = ctx.cv.WaitForNs(ctx.mu, 15ULL * kNsPerMs, [&] { return ctx.ready; });
    const uint64_t dt = MonotonicTimeNs() - t0;
    UMX_RTOS_CHECK(!ok);
    UMX_RTOS_CHECK(dt >= 5ULL * kNsPerMs);
  }

  pthread_attr_t attr;
  pthread_attr_init(&attr);
  pthread_attr_setstacksize(&attr, 1536);

  pthread_t tid{};
  UMX_RTOS_CHECK(pthread_create(&tid, &attr, &CvSignalerEntry, &ctx) == 0);
  pthread_attr_destroy(&attr);

  {
    LockGuard<Mutex> lk(ctx.mu);
    ctx.cv.Wait(ctx.mu, [&] { return ctx.started; });
    const bool ok = ctx.cv.WaitForNs(ctx.mu, 500ULL * kNsPerMs, [&] { return ctx.ready; });
    UMX_RTOS_CHECK(ok);
  }
  pthread_join(tid, nullptr);
  std::printf("[PASS] 2/12 umx_pal Mutex & CondVar cross-pthread wakeup + timeout\n");
}

// 3. Pluggable Allocator & 64B/128B aligned allocation
void TestAllocator() {
  using namespace umx::pal;
  g_alloc_cnt.store(0);
  g_free_cnt.store(0);
  UMX_RTOS_CHECK(SetAllocator(&RtosCountingAlloc, &RtosCountingFree));

  void *p64 = AllocAligned(96, 64);
  UMX_RTOS_CHECK(p64 != nullptr);
  UMX_RTOS_CHECK((reinterpret_cast<uintptr_t>(p64) & 63u) == 0u);
  std::memset(p64, 0x5A, 96);
  FreeAligned(p64);

  struct alignas(64) Aligned64 {
    uint32_t tag;
    explicit Aligned64(uint32_t t) : tag(t) {}
  };
  auto *obj = New<Aligned64>(0xCAFEBABEu);
  UMX_RTOS_CHECK(obj != nullptr);
  UMX_RTOS_CHECK((reinterpret_cast<uintptr_t>(obj) & 63u) == 0u);
  UMX_RTOS_CHECK(obj->tag == 0xCAFEBABEu);
  Delete(obj);

  UMX_RTOS_CHECK(g_alloc_cnt.load() == 2u);
  UMX_RTOS_CHECK(g_free_cnt.load() == 2u);
  UMX_RTOS_CHECK(SetAllocator(nullptr, nullptr));
  std::printf("[PASS] 3/12 umx_pal custom allocator & 64B aligned New/Delete\n");
}

// 4. umx_ev cross-pthread manual source ping-pong (30 rounds)
struct EvPingCtx {
  umx_ev_source_t *manual_src;
  std::atomic<int> consumed{0};
  int target{30};
};

void *EvProducerEntry(void *arg) {
  auto *ctx = static_cast<EvPingCtx *>(arg);
  for (int i = 1; i <= ctx->target; ++i) {
    UMX_RTOS_CHECK(umx_ev_manual_source_trigger(ctx->manual_src) == UMX_EV_OK);
    while (ctx->consumed.load(std::memory_order_acquire) < i) {
      umx::pal::ThreadYield();
    }
  }
  return nullptr;
}

void TestUmxEvCrossThread() {
  umx_ev_t ev = UMX_EV_INITIALIZER;
  umx_ev_source_t manual = UMX_EV_SOURCE_INITIALIZER;
  UMX_RTOS_CHECK(umx_ev_create(&ev) == UMX_EV_OK);
  UMX_RTOS_CHECK(umx_ev_manual_source_create(&manual) == UMX_EV_OK);
  manual.data.u32 = 0x1234u;
  UMX_RTOS_CHECK(umx_ev_add(&ev, &manual, 0) == UMX_EV_OK);

  EvPingCtx ctx{&manual, {0}, 30};
  pthread_attr_t attr;
  pthread_attr_init(&attr);
  pthread_attr_setstacksize(&attr, 1536);

  pthread_t prod{};
  UMX_RTOS_CHECK(pthread_create(&prod, &attr, &EvProducerEntry, &ctx) == 0);
  pthread_attr_destroy(&attr);

  umx_ev_source_t ready[2] = {};
  while (ctx.consumed.load(std::memory_order_relaxed) < ctx.target) {
    const int n = umx_ev_loop(&ev, ready, 2, 500);
    UMX_RTOS_CHECK(n == 1);
    UMX_RTOS_CHECK(ready[0].data.u32 == 0x1234u);
    UMX_RTOS_CHECK(umx_ev_manual_source_reset(&manual) == UMX_EV_OK);
    ctx.consumed.fetch_add(1, std::memory_order_release);
  }

  pthread_join(prod, nullptr);
  UMX_RTOS_CHECK(umx_ev_remove(&ev, &manual) == UMX_EV_OK);
  umx_ev_source_destroy(&manual);
  umx_ev_destroy(&ev);
  std::printf("[PASS] 4/12 umx_ev cross-pthread loop wakeup (30 rounds)\n");
}

// 5. umx_ev periodic timer on real RTOS tick clock + loopbreak
void TestUmxEvTimerAndLoopbreak() {
  umx_ev_t ev = UMX_EV_INITIALIZER;
  umx_ev_source_t timer = UMX_EV_SOURCE_INITIALIZER;
  UMX_RTOS_CHECK(umx_ev_create(&ev) == UMX_EV_OK);
  UMX_RTOS_CHECK(umx_ev_timer_source_create(&timer, 15, /*periodic=*/true) == UMX_EV_OK);
  timer.data.u32 = 99u;
  UMX_RTOS_CHECK(umx_ev_add(&ev, &timer, 0) == UMX_EV_OK);

  const uint64_t t0 = umx::pal::MonotonicTimeNs();
  umx_ev_source_t ready[1] = {};
  for (int tick = 0; tick < 3; ++tick) {
    const int n = umx_ev_loop(&ev, ready, 1, 500);
    UMX_RTOS_CHECK(n == 1);
    UMX_RTOS_CHECK(ready[0].data.u32 == 99u);
  }
  const uint64_t elapsed_ns = umx::pal::MonotonicTimeNs() - t0;
  UMX_RTOS_CHECK(elapsed_ns >= 25ULL * umx::pal::kNsPerMs);

  UMX_RTOS_CHECK(umx_ev_loopbreak(&ev) == UMX_EV_OK);
  UMX_RTOS_CHECK(umx_ev_loop(&ev, ready, 1, -1) == UMX_EV_ERR_CANCELED);

  UMX_RTOS_CHECK(umx_ev_remove(&ev, &timer) == UMX_EV_OK);
  umx_ev_source_destroy(&timer);
  umx_ev_destroy(&ev);
  std::printf("[PASS] 5/12 umx_ev periodic timer & loopbreak\n");
}

// 6. StaticRegion & HeapRegion + ShmRegion disabled stub on MCU
void TestRegionsOnMcu() {
  alignas(64) static uint8_t static_buf[256];
  umx::StaticRegion sr;
  UMX_RTOS_CHECK(sr.Attach(static_buf, sizeof(static_buf), 64) == UMX_OK);
  UMX_RTOS_CHECK(sr.valid() && sr.size() == 256u);

  umx::HeapRegion hr;
  UMX_RTOS_CHECK(hr.Allocate(256, 64) == UMX_OK);
  UMX_RTOS_CHECK(hr.valid());
  UMX_RTOS_CHECK((reinterpret_cast<uintptr_t>(hr.data()) & 63u) == 0u);

  char enc[64]{};
  char dec[64]{};
  UMX_RTOS_CHECK(umx::EncodeTopicFilename("/sensor/imu/0", enc, sizeof(enc)));
  UMX_RTOS_CHECK(umx::DecodeTopicFilename(enc, dec, sizeof(dec)));
  UMX_RTOS_CHECK(std::strcmp(dec, "/sensor/imu/0") == 0);

  umx::ShmRegion shm;
  UMX_RTOS_CHECK(shm.OpenOrCreate("/sensor/imu/0", 256, umx::ShmOpenOptions{},
                                  nullptr, nullptr, nullptr) ==
                 UMX_ERR_UNSUPPORTED);
  std::printf("[PASS] 6/12 umx StaticRegion, HeapRegion & SHM=OFF stub\n");
}

// 7. InlineRing zero-heap StaticRegion pub/sub + Loan + RejectNew on Cortex-M3
struct McuImuPod {
  uint32_t seq_val;
  int32_t gyro_xyz[3];
};
UMX_ASSERT_WIRE_POD(McuImuPod, 16);

void TestInlineRingOnMcu() {
  alignas(64) static uint8_t s_ring_buf[1024];

  umx::InlineRingConfig cfg{};
  cfg.type_hash = 0x11223344u;
  cfg.payload_size = sizeof(McuImuPod);
  cfg.payload_align = alignof(McuImuPod);
  cfg.queue_depth = 4;
  cfg.overflow = umx::OverflowPolicy::kOverwriteOldest;
  cfg.durability = umx::Durability::kVolatile;

  const size_t req = umx::InlineRing::RequiredBytes(cfg);
  UMX_RTOS_CHECK(req > 0u && req <= sizeof(s_ring_buf));

  umx::StaticRegion sr;
  UMX_RTOS_CHECK(sr.Attach(s_ring_buf, sizeof(s_ring_buf), 64) == UMX_OK);

  umx::InlineRing ring;
  UMX_RTOS_CHECK(ring.Init(sr.view(), cfg) == UMX_OK);

  umx::InlineWriter pub;
  umx::InlineReader sub;
  UMX_RTOS_CHECK(pub.Bind(ring, 5u) == UMX_OK);
  UMX_RTOS_CHECK(sub.Bind(ring, umx::ConsumePolicy::kSequential) == UMX_OK);

  for (uint32_t i = 0; i < 6; ++i) {
    McuImuPod p{i, {static_cast<int32_t>(i * 10), -20, 30}};
    UMX_RTOS_CHECK(pub.Publish(&p, 1000ULL + i) == UMX_OK);
  }
  // OverwriteOldest depth=4 -> dropped 0,1; retained 2,3,4,5.
  for (uint32_t expected = 2; expected < 6; ++expected) {
    McuImuPod out{};
    umx::SampleMeta meta{};
    UMX_RTOS_CHECK(sub.TryTake(&out, &meta) == UMX_OK);
    UMX_RTOS_CHECK(out.seq_val == expected);
    UMX_RTOS_CHECK(meta.stamp_ns == 1000ULL + expected);
    UMX_RTOS_CHECK(meta.source_id == 5u);
  }
  UMX_RTOS_CHECK(sub.dropped_count() == 2u);

  // Zero-copy Loan + Send on Cortex-M3
  {
    umx::InlineLoan loan;
    UMX_RTOS_CHECK(pub.Loan(&loan) == UMX_OK);
    auto *p = static_cast<McuImuPod *>(loan.data());
    p->seq_val = 99u;
    p->gyro_xyz[0] = 777;
    UMX_RTOS_CHECK(loan.Send(9999ULL, UMX_FLAG_KEYFRAME) == UMX_OK);
  }
  McuImuPod loan_out{};
  umx::SampleMeta loan_meta{};
  UMX_RTOS_CHECK(sub.TryTake(&loan_out, &loan_meta) == UMX_OK);
  UMX_RTOS_CHECK(loan_out.seq_val == 99u && loan_out.gyro_xyz[0] == 777);
  UMX_RTOS_CHECK(loan_meta.flags == UMX_FLAG_KEYFRAME);

  std::printf("[PASS] 7/12 umx InlineRing StaticRegion (%u B) lock-free on Cortex-M3\n",
              static_cast<unsigned>(req));
}

// 8. ZeroCopyRing contiguous ByteArena + Shrink-on-Send + 1-to-2 zero-copy on Cortex-M3
void TestZeroCopyRingOnMcu() {
  alignas(64) static uint8_t s_zc_buf[2304];

  umx::ZeroCopyRingConfig cfg{};
  cfg.type_hash = 0x55667788u;
  cfg.payload_align = 8;
  cfg.queue_depth = 8;
  cfg.arena_bytes = 512;
  cfg.max_subscribers = 2;
  cfg.overflow = umx::OverflowPolicy::kRejectNew;
  cfg.durability = umx::Durability::kTransientLocal;

  const size_t req = umx::ZeroCopyRing::RequiredBytes(cfg);
  UMX_RTOS_CHECK(req > 0u && req <= sizeof(s_zc_buf));

  umx::StaticRegion sr;
  UMX_RTOS_CHECK(sr.Attach(s_zc_buf, sizeof(s_zc_buf), 64) == UMX_OK);

  umx::ZeroCopyRing ring;
  UMX_RTOS_CHECK(ring.Init(sr.view(), cfg) == UMX_OK);

  umx::ZeroCopyWriter pub;
  umx::ZeroCopyReader sub1, sub2;
  UMX_RTOS_CHECK(pub.Bind(ring, 9u) == UMX_OK);
  UMX_RTOS_CHECK(sub1.Bind(ring) == UMX_OK);
  UMX_RTOS_CHECK(sub2.Bind(ring) == UMX_OK);

  // Reserve 128 B each time, commit only 20 B -> Shrink-on-Send fits 6 frames in 512 B!
  for (uint32_t i = 0; i < 6; ++i) {
    umx::ZeroCopyLoan loan;
    UMX_RTOS_CHECK(pub.LoanBytes(128u, &loan) == UMX_OK);
    for (uint32_t b = 0; b < 20u; ++b) {
      loan.bytes()[b] = static_cast<uint8_t>(i + b);
    }
    UMX_RTOS_CHECK(loan.Send(20u, 5000ULL + i) == UMX_OK);
  }

  for (uint32_t i = 0; i < 6; ++i) {
    umx::SampleView v1, v2;
    UMX_RTOS_CHECK(sub1.TryTakeView(&v1) == UMX_OK);
    UMX_RTOS_CHECK(sub2.TryTakeView(&v2) == UMX_OK);
    UMX_RTOS_CHECK(v1.bytes() == v2.bytes());  // True 1-writer 2-reader zero-copy!
    UMX_RTOS_CHECK(v1.size() == 20u && v1.bytes()[0] == static_cast<uint8_t>(i));
  }
  UMX_RTOS_CHECK(ring.FreeArenaBytes() == 512u);

  std::printf("[PASS] 8/12 umx ZeroCopyRing zero-hole ByteArena (%u B) on Cortex-M3\n",
              static_cast<unsigned>(req));
}

// 9. ChannelWake zero-RMW fast path + cross-pthread WaitForData & WaitAnyChannel on Cortex-M3
struct McuWakeCtx {
  umx::InlineRing *ring_a;
  umx::InlineRing *ring_b;
};

void *McuWakeProducerEntry(void *arg) {
  auto *ctx = static_cast<McuWakeCtx *>(arg);
  umx::InlineWriter pub_a, pub_b;
  UMX_RTOS_CHECK(pub_a.Bind(*ctx->ring_a, 1u) == UMX_OK);
  UMX_RTOS_CHECK(pub_b.Bind(*ctx->ring_b, 2u) == UMX_OK);

  // Wait until main thread parks on ring_a, then publish.
  while (ctx->ring_a->hot()->waiters.load(std::memory_order_acquire) == 0u) {
    umx::pal::ThreadYield();
  }
  McuImuPod p1{111u, {1, 2, 3}};
  UMX_RTOS_CHECK(pub_a.Publish(&p1) == UMX_OK);

  // Wait until main thread parks on WaitAnyChannel (ring_a + ring_b), then wake via ring_b.
  while (ctx->ring_b->hot()->waiters.load(std::memory_order_acquire) == 0u) {
    umx::pal::ThreadYield();
  }
  McuImuPod p2{222u, {4, 5, 6}};
  UMX_RTOS_CHECK(pub_b.Publish(&p2) == UMX_OK);
  return nullptr;
}

void TestChannelWakeOnMcu() {
  alignas(64) static uint8_t s_wake_a[768];
  alignas(64) static uint8_t s_wake_b[768];

  umx::InlineRingConfig cfg{};
  cfg.type_hash = 0x99887766u;
  cfg.payload_size = sizeof(McuImuPod);
  cfg.payload_align = alignof(McuImuPod);
  cfg.queue_depth = 2;
  cfg.scope = umx::Scope::kProcess;
  cfg.durability = umx::Durability::kVolatile;

  const size_t req = umx::InlineRing::RequiredBytes(cfg);
  UMX_RTOS_CHECK(req > 0u && req <= sizeof(s_wake_a));

  umx::StaticRegion sa, sb;
  UMX_RTOS_CHECK(sa.Attach(s_wake_a, sizeof(s_wake_a), 64) == UMX_OK);
  UMX_RTOS_CHECK(sb.Attach(s_wake_b, sizeof(s_wake_b), 64) == UMX_OK);

  umx::InlineRing ra, rb;
  UMX_RTOS_CHECK(ra.Init(sa.view(), cfg) == UMX_OK);
  UMX_RTOS_CHECK(rb.Init(sb.view(), cfg) == UMX_OK);

  // Verify zero-RMW fast path: publishing with 0 waiters leaves bell == 0.
  {
    umx::InlineWriter w;
    UMX_RTOS_CHECK(w.Bind(ra) == UMX_OK);
    McuImuPod p0{0u, {0, 0, 0}};
    UMX_RTOS_CHECK(w.Publish(&p0) == UMX_OK);
    UMX_RTOS_CHECK(ra.hot()->bell.load(std::memory_order_acquire) == 0u);
  }

  umx::InlineReader sub_a, sub_b;
  UMX_RTOS_CHECK(sub_a.Bind(ra) == UMX_OK);
  UMX_RTOS_CHECK(sub_b.Bind(rb) == UMX_OK);

  // Verify timeout when idle.
  UMX_RTOS_CHECK(sub_a.WaitForData(10LL * static_cast<int64_t>(umx::pal::kNsPerMs)) ==
                 UMX_ERR_TIMEOUT);

  McuWakeCtx ctx{&ra, &rb};
  pthread_attr_t attr;
  pthread_attr_init(&attr);
  pthread_attr_setstacksize(&attr, 1536);

  pthread_t tid{};
  UMX_RTOS_CHECK(pthread_create(&tid, &attr, &McuWakeProducerEntry, &ctx) == 0);
  pthread_attr_destroy(&attr);

  // 1) Single-channel WaitForData wakeup.
  UMX_RTOS_CHECK(sub_a.WaitForData(500LL * static_cast<int64_t>(umx::pal::kNsPerMs)) == UMX_OK);
  McuImuPod out{};
  UMX_RTOS_CHECK(sub_a.TryTake(&out) == UMX_OK && out.seq_val == 111u);

  // 2) Multi-channel WaitAnyChannel wakeup on channel index 1 (ring_b).
  const umx::WaitChannelItem items[2] = {sub_a.MakeWaitItem(), sub_b.MakeWaitItem()};
  size_t ready_idx = 99u;
  UMX_RTOS_CHECK(umx::WaitAnyChannel(items, 2,
                                     500LL * static_cast<int64_t>(umx::pal::kNsPerMs),
                                     &ready_idx) == UMX_OK);
  UMX_RTOS_CHECK(ready_idx == 1u);
  UMX_RTOS_CHECK(sub_b.TryTake(&out) == UMX_OK && out.seq_val == 222u);

  pthread_join(tid, nullptr);
  std::printf("[PASS] 9/12 umx ChannelWake WaitForData & WaitAnyChannel on Cortex-M3\n");
}

// 10. L3 Node + Topic<T>/TopicGroup<T> + RegisterStaticInline + C11 ABI on Cortex-M3
void TestNodeAndCAbiOnMcu() {
  alignas(64) static uint8_t s_node_static[768];

  umx::NodeOptions opts{};
  opts.domain = "mcu_dom";
  opts.source_id = 3u;
  umx::Node node(opts);
  UMX_RTOS_CHECK(node.valid());

  umx::InlineRingConfig scfg{};
  scfg.type_hash = umx::TypeHash<McuImuPod>();
  scfg.payload_size = sizeof(McuImuPod);
  scfg.payload_align = alignof(McuImuPod);
  scfg.queue_depth = 2u;
  UMX_RTOS_CHECK(umx::InlineRing::RequiredBytes(scfg) <= sizeof(s_node_static));
  UMX_RTOS_CHECK(node.RegisterStaticInline("/mcu/imu/0", s_node_static,
                                           sizeof(s_node_static), scfg) ==
                 UMX_OK);

  umx::TopicQos qos{};
  qos.queue_depth = 2u;
  qos.scope = umx::Scope::kProcess;
  const umx::TopicGroup<McuImuPod> kImu("/mcu/imu", qos);

  auto pub = node.Advertise(kImu[0]);
  auto sub = node.Subscribe(kImu[0]);
  UMX_RTOS_CHECK(pub.valid() && sub.valid());

  McuImuPod sample{321u, {10, -20, 30}};
  UMX_RTOS_CHECK(pub.Publish(sample, 1234ULL) == UMX_OK);

  McuImuPod out{};
  umx::SampleMeta meta{};
  UMX_RTOS_CHECK(sub.TryTake(&out, &meta) == UMX_OK);
  UMX_RTOS_CHECK(out.seq_val == 321u && out.gyro_xyz[2] == 30 &&
                 meta.source_id == 3u);

  // Verify ListTopics on MCU
  int listed = 0;
  UMX_RTOS_CHECK(node.ListTopics(
                     "/mcu/imu",
                     [](const umx::TopicInfo *info, void *raw) -> bool {
                       if (std::strcmp(info->topic, "/mcu/imu/0") == 0) {
                         ++(*static_cast<int *>(raw));
                       }
                       return true;
                     },
                     &listed) == UMX_OK);
  UMX_RTOS_CHECK(listed == 1);

  // Verify C11 ABI attaches to the exact same topic on Cortex-M3!
  umx_node_options_t copts;
  umx_node_options_default(&copts);
  copts.domain = "mcu_dom";
  umx_node_t *cnode = nullptr;
  UMX_RTOS_CHECK(umx_node_create(&copts, &cnode) == UMX_OK);

  umx_raw_sub_t *crsub = nullptr;
  UMX_RTOS_CHECK(umx_raw_sub_open(cnode, "/mcu/imu/0", UMX_CONSUME_SEQUENTIAL,
                                  &crsub) == UMX_OK);
  McuImuPod cout{};
  umx_sample_meta_t cmeta{};
  UMX_RTOS_CHECK(umx_raw_sub_try_take(crsub, &cout, sizeof(cout), &cmeta) ==
                 UMX_OK);
  UMX_RTOS_CHECK(cout.seq_val == 321u && cmeta.stamp_ns == 1234ULL);

  umx_raw_sub_destroy(crsub);
  umx_node_destroy(cnode);
  std::printf("[PASS] 10/12 umx Node, TopicGroup, RegisterStaticInline & C11 ABI on Cortex-M3\n");
}

// 11. Three-in-one EventLoop + AsyncDispatcher on Cortex-M3 (real RTOS pthread)
void TestEventLoopAndAsyncOnMcu() {
  alignas(64) static uint8_t s_el_buf[768];

  umx::NodeOptions opts{};
  opts.domain = "mcu_el_dom";
  umx::Node node(opts);
  UMX_RTOS_CHECK(node.valid());

  umx::InlineRingConfig scfg{};
  scfg.type_hash = umx::TypeHash<McuImuPod>();
  scfg.payload_size = sizeof(McuImuPod);
  scfg.payload_align = alignof(McuImuPod);
  scfg.queue_depth = 2u;
  scfg.durability = umx::Durability::kVolatile;
  UMX_RTOS_CHECK(node.RegisterStaticInline("/mcu/el", s_el_buf,
                                           sizeof(s_el_buf), scfg) == UMX_OK);

  umx::TopicQos qos{};
  qos.queue_depth = 2u;
  qos.durability = umx::Durability::kVolatile;
  qos.scope = umx::Scope::kProcess;
  auto pub = node.Advertise<McuImuPod>("/mcu/el", qos);
  auto sub = node.Subscribe<McuImuPod>("/mcu/el", qos);
  UMX_RTOS_CHECK(pub.valid() && sub.valid());

  // 1) Zero-thread EventLoop: OnDataWithDeadline + AddPeriodic
  {
    umx::EventLoop loop;
    int got = 0;
    int ticks = 0;
    auto h1 = loop.OnDataWithDeadline(
        sub, 100ULL * umx::pal::kNsPerMs,
        [&](const McuImuPod &p) { got += static_cast<int>(p.seq_val); },
        []() {});
    auto h2 = loop.AddPeriodic(10ULL * umx::pal::kNsPerMs, [&]() {
      ++ticks;
      if (ticks == 1) {
        McuImuPod m{50u, {1, 2, 3}};
        UMX_RTOS_CHECK(pub.Publish(m) == UMX_OK);
      } else if (ticks >= 2) {
        loop.Stop();
      }
    });
    UMX_RTOS_CHECK(h1.valid() && h2.valid());
    UMX_RTOS_CHECK(loop.Run() == UMX_OK);
    UMX_RTOS_CHECK(ticks >= 2 && got == 50);
  }

  // 2) Explicit AsyncDispatcher with compact 1536 B RTOS thread stack
  {
    umx::AsyncDispatcher disp;
    std::atomic<uint32_t> async_sum{0u};
    auto h = disp.OnData(sub, [&](const McuImuPod &p) {
      async_sum.fetch_add(p.seq_val, std::memory_order_release);
    });
    UMX_RTOS_CHECK(h.valid());

    umx::AsyncDispatcherOptions dopts{};
    dopts.stack_bytes = 1536u;
    UMX_RTOS_CHECK(disp.Start(dopts) == UMX_OK);

    McuImuPod m{77u, {4, 5, 6}};
    UMX_RTOS_CHECK(pub.Publish(m) == UMX_OK);

    const uint64_t t0 = umx::pal::MonotonicTimeNs();
    while (async_sum.load(std::memory_order_acquire) < 77u &&
           umx::pal::MonotonicTimeNs() - t0 < 500ULL * umx::pal::kNsPerMs) {
      umx::pal::ThreadYield();
    }
    UMX_RTOS_CHECK(async_sum.load(std::memory_order_acquire) == 77u);
    UMX_RTOS_CHECK(disp.Remove(h));
    disp.Stop();
  }

  std::printf("[PASS] 11/12 umx EventLoop & AsyncDispatcher on Cortex-M3\n");
}

// 12. v0.2 Lifespan filtering & dynamic OnGroupData hot discovery on Cortex-M3
void TestLifespanAndOnGroupDataOnMcu() {
  alignas(64) static uint8_t s_g0[768];
  alignas(64) static uint8_t s_g1[768];

  g_sim_ms.store(500u, std::memory_order_release);
  umx::pal::SetClockHook(&ReadSimNs);

  umx::NodeOptions opts{};
  opts.domain = "mcu_v02_dom";
  umx::Node node(opts);
  UMX_RTOS_CHECK(node.valid());

  umx::InlineRingConfig scfg{};
  scfg.type_hash = umx::TypeHash<McuImuPod>();
  scfg.payload_size = sizeof(McuImuPod);
  scfg.payload_align = alignof(McuImuPod);
  scfg.queue_depth = 2u;
  UMX_RTOS_CHECK(node.RegisterStaticInline("/mcu/grp/0", s_g0, sizeof(s_g0),
                                           scfg) == UMX_OK);

  umx::TopicQos qos{};
  qos.queue_depth = 2u;
  qos.scope = umx::Scope::kProcess;
  const umx::TopicGroup<McuImuPod> kGrp("/mcu/grp", qos);

  auto p0 = node.Advertise(kGrp[0]);
  UMX_RTOS_CHECK(p0.valid());
  McuImuPod old_m{1u, {0, 0, 0}};
  UMX_RTOS_CHECK(p0.Publish(old_m) == UMX_OK);

  // Advance sim clock by 100 ms -> old_m expires under 50 ms max_age_ns!
  g_sim_ms.store(600u, std::memory_order_release);
  umx::EventLoop loop;
  umx::GroupWatchOptions gopts{};
  gopts.poll_interval_ns = 20ULL * umx::pal::kNsPerMs;
  gopts.max_age_ns = 50ULL * umx::pal::kNsPerMs;

  int sum = 0;
  int seen_g1 = 0;
  auto gh = loop.OnGroupData(
      node, kGrp,
      [&](const char *key, const McuImuPod &m) {
        sum += static_cast<int>(m.seq_val);
        if (std::strcmp(key, "1") == 0) seen_g1 = 1;
      },
      gopts);
  UMX_RTOS_CHECK(gh.valid());

  // old_m at t=500ms must be expired at t=600ms!
  UMX_RTOS_CHECK(loop.RunOnce(0) == UMX_ERR_TIMEOUT);
  UMX_RTOS_CHECK(sum == 0);

  // Hot-plug /mcu/grp/1 and publish fresh sample on both!
  UMX_RTOS_CHECK(node.RegisterStaticInline("/mcu/grp/1", s_g1, sizeof(s_g1),
                                           scfg) == UMX_OK);
  auto p1 = node.Advertise(kGrp[1]);
  UMX_RTOS_CHECK(p1.valid());
  McuImuPod m0{10u, {1, 2, 3}};
  McuImuPod m1{20u, {4, 5, 6}};
  UMX_RTOS_CHECK(p0.Publish(m0) == UMX_OK);
  UMX_RTOS_CHECK(p1.Publish(m1) == UMX_OK);

  g_sim_ms.store(620u, std::memory_order_release);
  UMX_RTOS_CHECK(loop.RunOnce(0) == UMX_OK);
  UMX_RTOS_CHECK(sum == 30 && seen_g1 == 1);
  UMX_RTOS_CHECK(loop.Remove(gh));

  umx::pal::SetClockHook(nullptr);
  std::printf("[PASS] 12/13 umx v0.2 Lifespan & OnGroupData hot discovery on Cortex-M3\n");
}

// 13. v0.2 SpscByteRing & Kafka mixed strict/best-effort + ConsumerGroup on Cortex-M3
void TestSpscAndKafkaOnMcu() {
  // SpscByteRing empty-wrap > cap/2 check
  umx::StaticSpscByteRing<32> br;
  uint8_t src[32];
  uint8_t dst[32]{};
  for (uint32_t i = 0; i < 32u; ++i) src[i] = static_cast<uint8_t>(i + 1u);
  UMX_RTOS_CHECK(br.WriteAll(src, 20u));
  UMX_RTOS_CHECK(br.Read(dst, 20u) == 20u);
  auto sp = br.Reserve(32u);
  UMX_RTOS_CHECK(sp.valid() && sp.capacity == 32u);
  std::memcpy(sp.data, src, 32u);
  br.Commit(sp, 32u);
  UMX_RTOS_CHECK(br.Read(dst, 32u) == 32u);
  UMX_RTOS_CHECK(std::memcmp(src, dst, 32u) == 0);

  // Mixed kStrict + kBestEffort + kAtLeastOneConsumed + ConsumerGroup on StaticRegion
  alignas(64) static uint8_t s_kafka_buf[768];
  umx::InlineRingConfig cfg{};
  cfg.type_hash = umx::TypeHash<McuImuPod>();
  cfg.payload_size = sizeof(McuImuPod);
  cfg.payload_align = alignof(McuImuPod);
  cfg.queue_depth = 2u;
  cfg.overflow = umx::OverflowPolicy::kOverwriteOldest;
  cfg.durability = umx::Durability::kVolatile;
  cfg.retention = umx::RetentionPolicy::kAtLeastOneConsumed;
  cfg.scope = umx::Scope::kProcess;

  umx::StaticRegion sr;
  UMX_RTOS_CHECK(sr.Attach(s_kafka_buf, sizeof(s_kafka_buf), 64u) == UMX_OK);
  umx::InlineRing ring;
  UMX_RTOS_CHECK(ring.Init(sr.view(), cfg) == UMX_OK);

  umx::InlineWriter pub;
  UMX_RTOS_CHECK(pub.Bind(ring, 1u) == UMX_OK);
  McuImuPod p1{11u, {1, 2, 3}};
  McuImuPod p2{22u, {4, 5, 6}};
  McuImuPod p3{33u, {7, 8, 9}};
  UMX_RTOS_CHECK(pub.Publish(&p1) == UMX_OK);
  UMX_RTOS_CHECK(pub.Publish(&p2) == UMX_OK);
  UMX_RTOS_CHECK(pub.Publish(&p3) == UMX_ERR_FULL);

  umx::SubscribeOptions gopts{};
  gopts.delivery = umx::DeliveryMode::kStrict;
  gopts.group_id = 7u;
  umx::InlineReader gw1, gw2;
  UMX_RTOS_CHECK(gw1.Bind(ring, gopts) == UMX_OK);
  UMX_RTOS_CHECK(gw2.Bind(ring, gopts) == UMX_OK);

  McuImuPod o1{}, o2{};
  UMX_RTOS_CHECK(gw1.TryTake(&o1) == UMX_OK && o1.seq_val == 11u);
  UMX_RTOS_CHECK(gw2.TryTake(&o2) == UMX_OK && o2.seq_val == 22u);
  UMX_RTOS_CHECK(pub.Publish(&p3) == UMX_OK);
  UMX_RTOS_CHECK(gw1.TryTake(&o1) == UMX_OK && o1.seq_val == 33u);

  std::printf("[PASS] 13/14 umx v0.2 SpscByteRing & Kafka strict/group on Cortex-M3\n");
}

// 14. Mode C FramePool static zero-heap zero-copy fixed-size frame sharing on Cortex-M3
void TestFramePoolOnMcu() {
  alignas(64) static uint8_t s_fp_buf[1536];

  umx::FramePoolConfig cfg{};
  cfg.type_hash = 0xCAFEBABEu;
  cfg.frame_bytes = 64u;
  cfg.payload_align = 64u;
  cfg.slot_count = 4u;
  cfg.max_subscribers = 2u;
  cfg.durability = umx::Durability::kVolatile;
  cfg.scope = umx::Scope::kProcess;

  const size_t req = umx::FramePool::RequiredBytes(cfg);
  UMX_RTOS_CHECK(req > 0u && req <= sizeof(s_fp_buf));

  umx::StaticRegion sr;
  UMX_RTOS_CHECK(sr.Attach(s_fp_buf, sizeof(s_fp_buf), 64u) == UMX_OK);

  umx::FramePool pool;
  UMX_RTOS_CHECK(pool.Init(sr.view(), cfg) == UMX_OK);

  umx::FramePoolWriter pub;
  umx::FramePoolReader sub1, sub2;
  UMX_RTOS_CHECK(pub.Bind(pool, 9u) == UMX_OK);
  UMX_RTOS_CHECK(sub1.Bind(pool) == UMX_OK);
  UMX_RTOS_CHECK(sub2.Bind(pool) == UMX_OK);

  umx::FramePoolLoan loan;
  UMX_RTOS_CHECK(pub.LoanFrame(&loan) == UMX_OK);
  UMX_RTOS_CHECK((reinterpret_cast<uintptr_t>(loan.data()) & 63u) == 0u);
  std::memset(loan.data(), 0x5A, 64u);
  const void *loan_ptr = loan.data();
  UMX_RTOS_CHECK(loan.Send(64u, 7777ULL, UMX_FLAG_KEYFRAME) == UMX_OK);

  umx::FramePoolView v1, v2;
  UMX_RTOS_CHECK(sub1.TryTakeView(&v1) == UMX_OK);
  UMX_RTOS_CHECK(sub2.TryTakeView(&v2) == UMX_OK);
  UMX_RTOS_CHECK(v1.data() == loan_ptr && v2.data() == loan_ptr);
  UMX_RTOS_CHECK(v1.size() == 64u && v1.meta().flags == UMX_FLAG_KEYFRAME);
  UMX_RTOS_CHECK(static_cast<const uint8_t *>(v1.data())[63] == 0x5Au);

  // While sub2 holds v2, publisher can still cycle remaining 3 slots without blocking.
  v1.Release();
  for (uint32_t i = 0; i < 6u; ++i) {
    umx::FramePoolLoan next;
    UMX_RTOS_CHECK(pub.LoanFrame(&next) == UMX_OK);
    UMX_RTOS_CHECK(next.data() != v2.data());
    UMX_RTOS_CHECK(next.Send(32u) == UMX_OK);
  }
  UMX_RTOS_CHECK(static_cast<const uint8_t *>(v2.data())[0] == 0x5Au);
  v2.Release();

  std::printf("[PASS] 14/15 umx Mode C FramePool (%u B) 64B-aligned zero-copy on Cortex-M3\n",
              static_cast<unsigned>(req));
}

// 15. umx_link COBS + CRC-32C + lossy UART ARQ Bridge on Cortex-M3 (64 KB SRAM)
class McuLossyRingTransport final : public umx::link::ByteTransport {
 public:
  McuLossyRingTransport(umx::SpscByteRing *tx, umx::SpscByteRing *rx,
                        bool inject_drop)
      : tx_(tx), rx_(rx), inject_drop_(inject_drop) {}

  size_t Write(const uint8_t *data, size_t len) noexcept override {
    size_t written = 0u;
    for (size_t i = 0u; i < len; ++i) {
      ++byte_counter_;
      // Deterministically corrupt 1 byte in the first frame to force CRC error + ARQ retry!
      uint8_t b = data[i];
      if (inject_drop_ && byte_counter_ == 12u) {
        b ^= 0xFFu;
      }
      if (!tx_->WriteAll(&b, 1u)) break;
      ++written;
    }
    return written;
  }

  size_t Read(uint8_t *dst, size_t max_len) noexcept override {
    return rx_->Read(dst, max_len);
  }

 private:
  umx::SpscByteRing *tx_;
  umx::SpscByteRing *rx_;
  bool inject_drop_;
  uint32_t byte_counter_{0u};
};

static uint64_t g_mcu_link_sim_ns = 1000000000ULL;
static uint64_t McuLinkSimClock() noexcept { return g_mcu_link_sim_ns; }

void TestUmxLinkFaultyUartOnMcu() {
  // Verify RFC 3720 CRC-32C vector on Cortex-M3
  const uint8_t vec[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
  UMX_RTOS_CHECK(umx::link::Crc32c(vec, sizeof(vec)) == 0xE3069283u);

  g_mcu_link_sim_ns = 1000000000ULL;
  umx::pal::SetClockHook(&McuLinkSimClock);

  static umx::StaticSpscByteRing<256> ab, ba;
  ab.Reset();
  ba.Reset();
  McuLossyRingTransport tr_a(&ab, &ba, true);
  McuLossyRingTransport tr_b(&ba, &ab, false);

  umx::NodeOptions oa{}, ob{};
  oa.domain = "mcu_la";
  ob.domain = "mcu_lb";
  umx::Node na(oa), nb(ob);
  UMX_RTOS_CHECK(na.valid() && nb.valid());

  umx::link::BridgeOptions bopts{};
  bopts.max_frame_payload = 32u;
  bopts.tx_ring_bytes = 256u;
  bopts.arq_window_size = 2u;
  bopts.max_rules = 2u;
  bopts.max_endpoints = 2u;
  bopts.arq_rto_ns = 5ULL * umx::pal::kNsPerMs;
  bopts.arq_max_retries = 10u;

  umx::link::Bridge br_a, br_b;
  UMX_RTOS_CHECK(br_a.Init(na, tr_a, bopts) == UMX_OK);
  UMX_RTOS_CHECK(br_b.Init(nb, tr_b, bopts) == UMX_OK);

  umx::link::ExportRule er{};
  er.local_prefix = "/cmd";
  er.remote_prefix = "/cmd";
  er.reliable = true;
  UMX_RTOS_CHECK(br_a.AddExportRule(er) == UMX_OK);

  umx::link::ImportRule ir{};
  ir.remote_prefix = "/cmd";
  ir.local_prefix = "/cmd";
  UMX_RTOS_CHECK(br_b.AddImportRule(ir) == UMX_OK);

  umx::TopicQos tx_qos{};
  tx_qos.queue_depth = 4u;
  tx_qos.scope = umx::Scope::kExportable;
  umx::TopicQos rx_qos{};
  rx_qos.queue_depth = 4u;
  rx_qos.scope = umx::Scope::kProcess;

  umx::Topic<McuImuPod> t_tx("/cmd/move", tx_qos);
  umx::Topic<McuImuPod> t_rx("/cmd/move", rx_qos);
  auto pub = na.Advertise(t_tx);
  auto sub = nb.Subscribe(t_rx);
  UMX_RTOS_CHECK(pub.valid() && sub.valid());

  UMX_RTOS_CHECK(pub.Publish(McuImuPod{1u, {10, 20, 30}}) == UMX_OK);
  UMX_RTOS_CHECK(pub.Publish(McuImuPod{2u, {40, 50, 60}}) == UMX_OK);

  uint32_t rx_count = 0u;
  uint32_t seen_mask = 0u;
  for (uint32_t i = 0u; i < 40u && rx_count < 2u; ++i) {
    br_a.Poll();
    br_b.Poll();
    br_a.Poll();
    McuImuPod out{};
    while (sub.TryTake(&out) == UMX_OK) {
      ++rx_count;
      UMX_RTOS_CHECK(out.seq_val == 1u || out.seq_val == 2u);
      seen_mask |= (1u << out.seq_val);
    }
    if (rx_count < 2u) {
      g_mcu_link_sim_ns += 6ULL * umx::pal::kNsPerMs;
    }
  }
  umx::pal::SetClockHook(nullptr);
  UMX_RTOS_CHECK(rx_count == 2u && seen_mask == 0x6u);
  UMX_RTOS_CHECK(br_b.stats().rx_crc_errors + br_b.stats().rx_cobs_errors >= 1u);
  UMX_RTOS_CHECK(br_a.stats().tx_retransmits >= 1u);

  std::printf("[PASS] 15/16 umx_link COBS+CRC32C+ARQ lossy UART Bridge on Cortex-M3\n");
}

// 16. Zero-heap umx_wq WorkQueue coalescing & TypedSubWorkItem on Cortex-M3
void TestWorkQueueOnMcu() {
  umx::wq::WorkQueue wq;
  uint32_t runs = 0u;
  umx::wq::WorkItem w(
      [](void *ctx) { ++(*static_cast<uint32_t *>(ctx)); }, &runs);

  // Coalescing: 5 schedules -> 1 execution, zero heap!
  for (int i = 0; i < 5; ++i) {
    UMX_RTOS_CHECK(wq.ScheduleNow(w));
  }
  UMX_RTOS_CHECK(wq.pending_ready() == 1u);
  UMX_RTOS_CHECK(wq.RunOnce(0));
  UMX_RTOS_CHECK(!wq.RunOnce(0));
  UMX_RTOS_CHECK(runs == 1u);

  // TypedSubWorkItem draining static InlineRing on WorkQueue
  alignas(64) static uint8_t s_wq_ring[768];
  umx::NodeOptions no{};
  no.domain = "mcu_wq";
  umx::Node node(no);
  UMX_RTOS_CHECK(node.valid());

  umx::InlineRingConfig icfg{};
  icfg.type_hash = umx::TypeHash<McuImuPod>();
  icfg.payload_size = sizeof(McuImuPod);
  icfg.payload_align = alignof(McuImuPod);
  icfg.queue_depth = 2u;
  icfg.scope = umx::Scope::kProcess;
  UMX_RTOS_CHECK(node.RegisterStaticInline("/wq/imu", s_wq_ring,
                                           sizeof(s_wq_ring), icfg) == UMX_OK);

  umx::TopicQos tq{};
  tq.queue_depth = 2u;
  tq.scope = umx::Scope::kProcess;
  umx::Topic<McuImuPod> top("/wq/imu", tq);
  auto pub = node.Advertise(top);
  auto sub = node.Subscribe(top);
  UMX_RTOS_CHECK(pub.valid() && sub.valid());

  uint32_t sub_sum = 0u;
  umx::wq::TypedSubWorkItem<McuImuPod, 4u> swi;
  UMX_RTOS_CHECK(swi.Init(
      wq, sub,
      [](const McuImuPod &m, const umx::SampleMeta & /*meta*/, void *ctx) {
        *static_cast<uint32_t *>(ctx) += m.seq_val;
      },
      &sub_sum));

  UMX_RTOS_CHECK(pub.Publish(McuImuPod{10u, {0, 0, 0}}) == UMX_OK);
  UMX_RTOS_CHECK(pub.Publish(McuImuPod{20u, {0, 0, 0}}) == UMX_OK);
  UMX_RTOS_CHECK(swi.Notify());
  UMX_RTOS_CHECK(swi.Notify());  // Coalesced!
  UMX_RTOS_CHECK(wq.RunOnce(0));
  UMX_RTOS_CHECK(sub_sum == 30u);

  std::printf("[PASS] 16/16 umx_wq zero-heap WorkQueue & SubWorkItem on Cortex-M3\n");
}

int RunAllSmokeTests(const char *platform_banner) {
  std::printf("=== UMX v0.2 %s Cortex-M3 POSIX Smoke Suite ===\n", platform_banner);
  TestClock();
  TestMutexAndCondVar();
  TestAllocator();
  TestUmxEvCrossThread();
  TestUmxEvTimerAndLoopbreak();
  TestRegionsOnMcu();
  TestInlineRingOnMcu();
  TestZeroCopyRingOnMcu();
  TestChannelWakeOnMcu();
  TestNodeAndCAbiOnMcu();
  TestEventLoopAndAsyncOnMcu();
  TestLifespanAndOnGroupDataOnMcu();
  TestSpscAndKafkaOnMcu();
  TestFramePoolOnMcu();
  TestUmxLinkFaultyUartOnMcu();
  TestWorkQueueOnMcu();
  std::printf("UMX_RTOS_ALL_PASS (%s)\n", platform_banner);
  std::fflush(stdout);
  QemuExit(0);
  return 0;
}

}  // namespace

#if defined(UMX_RTOS_NUTTX)
extern "C" int umx_smoke_main(int argc, char *argv[]) {
  (void)argc;
  (void)argv;
  return RunAllSmokeTests("Apache NuttX");
}
#else
int main() { return RunAllSmokeTests("Zephyr"); }
#endif
