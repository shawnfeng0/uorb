/**
 * @file umx_rtos_smoke.cc
 * Hardware-emulated RTOS POSIX verification suite for Zephyr & Apache NuttX
 * running on ARM Cortex-M3 (64 KB SRAM) under QEMU.
 *
 * Strictly C++14 with -fno-exceptions -fno-rtti.
 */

#include <umx/region.h>
#include <umx/types.h>
#include <umx_ev/umx_ev.h>
#include <umx_pal/pal.h>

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
  std::printf("[PASS] 1/6 umx_pal clock & sim-time hook (kCacheLineSize=%u)\n",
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
  std::printf("[PASS] 2/6 umx_pal Mutex & CondVar cross-pthread wakeup + timeout\n");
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
  std::printf("[PASS] 3/6 umx_pal custom allocator & 64B aligned New/Delete\n");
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
  std::printf("[PASS] 4/6 umx_ev cross-pthread loop wakeup (30 rounds)\n");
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
  std::printf("[PASS] 5/6 umx_ev periodic timer & loopbreak\n");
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
  std::printf("[PASS] 6/6 umx StaticRegion, HeapRegion & SHM=OFF stub\n");
}

int RunAllSmokeTests(const char *platform_banner) {
  std::printf("=== UMX v0.1 %s Cortex-M3 POSIX Smoke Suite ===\n", platform_banner);
  TestClock();
  TestMutexAndCondVar();
  TestAllocator();
  TestUmxEvCrossThread();
  TestUmxEvTimerAndLoopbreak();
  TestRegionsOnMcu();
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
