#include <umx/inline_ring.h>
#include <umx/region.h>
#include <umx/wake.h>
#include <umx/zero_copy_ring.h>

#include <gtest/gtest.h>

#include <atomic>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <thread>

#if UMX_ENABLE_SHM
#include <csignal>
#include <pthread.h>
#include <sys/wait.h>
#include <unistd.h>
#endif

namespace {

struct WakePod {
  uint32_t seq_no;
  uint32_t magic;
};
UMX_ASSERT_WIRE_POD(WakePod, 8);

std::atomic<uint64_t> g_sim_clock_ns{0u};
uint64_t ReadWakeSimClock() {
  return g_sim_clock_ns.load(std::memory_order_acquire);
}

#if UMX_ENABLE_SHM
std::atomic<uint32_t> g_sigusr1_hits{0u};
void SigUsr1Handler(int /*sig*/) {
  g_sigusr1_hits.fetch_add(1u, std::memory_order_relaxed);
}

std::string MakeWakeDomain(const char *tag) {
  char buf[48];
  std::snprintf(buf, sizeof(buf), "wk_%s_%d", tag, static_cast<int>(::getpid()));
  return buf;
}

umx_err InitWakeInlineShm(void *addr, size_t size, bool was_abandoned,
                          void *ctx) {
  const auto *cfg = static_cast<const umx::InlineRingConfig *>(ctx);
  umx::InlineRing r;
  return r.Init(umx::RegionView{static_cast<uint8_t *>(addr), size}, *cfg,
                was_abandoned);
}

umx_err VerifyWakeInlineShm(const void *addr, size_t size, void *ctx) {
  const auto *cfg = static_cast<const umx::InlineRingConfig *>(ctx);
  umx::InlineRing r;
  return r.Attach(
      umx::RegionView{const_cast<uint8_t *>(static_cast<const uint8_t *>(addr)),
                      size},
      *cfg);
}

umx_err InitWakeZcShm(void *addr, size_t size, bool was_abandoned, void *ctx) {
  const auto *cfg = static_cast<const umx::ZeroCopyRingConfig *>(ctx);
  umx::ZeroCopyRing r;
  return r.Init(umx::RegionView{static_cast<uint8_t *>(addr), size}, *cfg,
                was_abandoned);
}

umx_err VerifyWakeZcShm(const void *addr, size_t size, void *ctx) {
  const auto *cfg = static_cast<const umx::ZeroCopyRingConfig *>(ctx);
  umx::ZeroCopyRing r;
  return r.Attach(
      umx::RegionView{const_cast<uint8_t *>(static_cast<const uint8_t *>(addr)),
                      size},
      *cfg);
}
#endif

}  // namespace

TEST(UmxWakeTest, FastPathZeroBellMutationWhenNoWaiters) {
  // 1) InlineRing fast path: 5000 publishes with 0 sleepers must leave bell == 0.
  umx::InlineRingConfig icfg{};
  icfg.payload_size = sizeof(WakePod);
  icfg.payload_align = alignof(WakePod);
  icfg.queue_depth = 8;
  icfg.scope = umx::Scope::kProcess;

  umx::HeapRegion imem;
  ASSERT_EQ(imem.Allocate(umx::InlineRing::RequiredBytes(icfg), 64), UMX_OK);
  umx::InlineRing iring;
  ASSERT_EQ(iring.Init(imem.view(), icfg), UMX_OK);

  umx::InlineWriter iwriter;
  ASSERT_EQ(iwriter.Bind(iring), UMX_OK);
  for (uint32_t i = 0; i < 5000u; ++i) {
    const WakePod p{i, 0xCAFEu};
    ASSERT_EQ(iwriter.Publish(&p), UMX_OK);
  }
  EXPECT_EQ(iring.hot()->waiters.load(std::memory_order_acquire), 0u);
  EXPECT_EQ(iring.hot()->bell.load(std::memory_order_acquire), 0u);

  // 2) ZeroCopyRing fast path: 500 publishes with 0 sleepers must leave bell == 0.
  umx::ZeroCopyRingConfig zcfg{};
  zcfg.payload_align = 64;
  zcfg.queue_depth = 8;
  zcfg.arena_bytes = 4096;
  zcfg.scope = umx::Scope::kProcess;

  umx::HeapRegion zmem;
  ASSERT_EQ(zmem.Allocate(umx::ZeroCopyRing::RequiredBytes(zcfg), 64), UMX_OK);
  umx::ZeroCopyRing zring;
  ASSERT_EQ(zring.Init(zmem.view(), zcfg), UMX_OK);

  umx::ZeroCopyWriter zwriter;
  ASSERT_EQ(zwriter.Bind(zring), UMX_OK);
  const uint8_t payload[64]{1, 2, 3, 4};
  for (uint32_t i = 0; i < 500u; ++i) {
    ASSERT_EQ(zwriter.Publish(payload, sizeof(payload)), UMX_OK);
  }
  EXPECT_EQ(zring.hot()->waiters.load(std::memory_order_acquire), 0u);
  EXPECT_EQ(zring.hot()->bell.load(std::memory_order_acquire), 0u);
}

TEST(UmxWakeTest, TimeoutZeroRealTimeoutAndSimClockHook) {
  umx::InlineRingConfig cfg{};
  cfg.payload_size = sizeof(WakePod);
  cfg.payload_align = alignof(WakePod);
  cfg.queue_depth = 4;
  cfg.scope = umx::Scope::kProcess;
  cfg.durability = umx::Durability::kVolatile;

  umx::HeapRegion mem;
  ASSERT_EQ(mem.Allocate(umx::InlineRing::RequiredBytes(cfg), 64), UMX_OK);
  umx::InlineRing ring;
  ASSERT_EQ(ring.Init(mem.view(), cfg), UMX_OK);

  umx::InlineReader reader;
  ASSERT_EQ(reader.Bind(ring), UMX_OK);

  // timeout_ns == 0 returns immediately.
  EXPECT_EQ(reader.WaitForData(0), UMX_ERR_TIMEOUT);

  // Real wall timeout (~25 ms).
  const uint64_t t0 = umx::pal::MonotonicTimeNs();
  EXPECT_EQ(reader.WaitForData(25LL * static_cast<int64_t>(umx::pal::kNsPerMs)),
            UMX_ERR_TIMEOUT);
  const uint64_t dt_ns = umx::pal::MonotonicTimeNs() - t0;
  EXPECT_GE(dt_ns, 15ULL * umx::pal::kNsPerMs);

  // Simulated clock hook: 5000 ms simulated timeout completes in < 100 ms real time!
  g_sim_clock_ns.store(1000000ULL, std::memory_order_release);
  umx::pal::SetClockHook(&ReadWakeSimClock);

  const uint64_t wall0 = [&] {
    umx::pal::SetClockHook(nullptr);
    const uint64_t v = umx::pal::MonotonicTimeNs();
    umx::pal::SetClockHook(&ReadWakeSimClock);
    return v;
  }();

  std::thread clock_driver([&] {
    ::usleep(8000);
    g_sim_clock_ns.fetch_add(6000ULL * umx::pal::kNsPerMs,
                             std::memory_order_release);
  });

  const umx_err err =
      reader.WaitForData(5000LL * static_cast<int64_t>(umx::pal::kNsPerMs));
  clock_driver.join();
  umx::pal::SetClockHook(nullptr);

  const uint64_t wall_dt = umx::pal::MonotonicTimeNs() - wall0;
  EXPECT_EQ(err, UMX_ERR_TIMEOUT);
  EXPECT_LT(wall_dt, 500ULL * umx::pal::kNsPerMs);
}

TEST(UmxWakeTest, CancelFlagWakesBlockedReaderImmediately) {
  umx::InlineRingConfig cfg{};
  cfg.payload_size = sizeof(WakePod);
  cfg.payload_align = alignof(WakePod);
  cfg.queue_depth = 4;
  cfg.scope = umx::Scope::kProcess;

  umx::HeapRegion mem;
  ASSERT_EQ(mem.Allocate(umx::InlineRing::RequiredBytes(cfg), 64), UMX_OK);
  umx::InlineRing ring;
  ASSERT_EQ(ring.Init(mem.view(), cfg), UMX_OK);

  umx::InlineReader reader;
  ASSERT_EQ(reader.Bind(ring), UMX_OK);

  std::atomic<bool> cancel{false};
  std::thread canceler([&] {
    while (ring.hot()->waiters.load(std::memory_order_acquire) == 0u) {
      umx::pal::ThreadYield();
    }
    cancel.store(true, std::memory_order_seq_cst);
    umx::NotifyChannel(ring.hot(), /*shared=*/false);
  });

  EXPECT_EQ(reader.WaitForData(-1, &cancel), UMX_ERR_CANCELED);
  canceler.join();
  EXPECT_EQ(ring.hot()->waiters.load(std::memory_order_acquire), 0u);
}

TEST(UmxWakeTest, IntraProcessInlineAndZeroCopyWaitForDataPingPong) {
  // Exercise both Scope::kProcess (private) and Scope::kMachine (shared) flags
  // on HeapRegion to verify Linux futex & macOS os_sync flag compatibility.
  for (int mode = 0; mode < 2; ++mode) {
    const umx::Scope scope =
        (mode == 0) ? umx::Scope::kProcess : umx::Scope::kMachine;

    umx::InlineRingConfig icfg{};
    icfg.payload_size = sizeof(WakePod);
    icfg.payload_align = alignof(WakePod);
    icfg.queue_depth = 4;
    icfg.scope = scope;
    icfg.overflow = umx::OverflowPolicy::kRejectNew;
    icfg.durability = umx::Durability::kVolatile;

    umx::HeapRegion imem;
    ASSERT_EQ(imem.Allocate(umx::InlineRing::RequiredBytes(icfg), 64), UMX_OK);
    umx::InlineRing iring;
    ASSERT_EQ(iring.Init(imem.view(), icfg), UMX_OK);

    umx::ZeroCopyRingConfig zcfg{};
    zcfg.payload_align = 64;
    zcfg.queue_depth = 4;
    zcfg.arena_bytes = 4096;
    zcfg.scope = scope;
    zcfg.overflow = umx::OverflowPolicy::kRejectNew;
    zcfg.durability = umx::Durability::kVolatile;

    umx::HeapRegion zmem;
    ASSERT_EQ(zmem.Allocate(umx::ZeroCopyRing::RequiredBytes(zcfg), 64), UMX_OK);
    umx::ZeroCopyRing zring;
    ASSERT_EQ(zring.Init(zmem.view(), zcfg), UMX_OK);

    umx::InlineWriter ipub;
    umx::InlineReader isub;
    umx::ZeroCopyWriter zpub;
    umx::ZeroCopyReader zsub;
    ASSERT_EQ(ipub.Bind(iring), UMX_OK);
    ASSERT_EQ(isub.Bind(iring), UMX_OK);
    ASSERT_EQ(zpub.Bind(zring), UMX_OK);
    ASSERT_EQ(zsub.Bind(zring), UMX_OK);

    constexpr uint32_t kRounds = 150;
    const int64_t kTimeoutNs = 2LL * static_cast<int64_t>(umx::pal::kNsPerSec);

    std::thread responder([&] {
      for (uint32_t r = 0; r < kRounds; ++r) {
        ASSERT_EQ(isub.WaitForData(kTimeoutNs), UMX_OK);
        WakePod req{};
        ASSERT_EQ(isub.TryTake(&req), UMX_OK);
        ASSERT_EQ(req.seq_no, r);

        umx::ZeroCopyLoan loan;
        ASSERT_EQ(zpub.LoanBytes(64u, &loan), UMX_OK);
        std::memcpy(loan.bytes(), &req, sizeof(req));
        ASSERT_EQ(loan.Send(sizeof(req)), UMX_OK);
      }
    });

    for (uint32_t r = 0; r < kRounds; ++r) {
      const WakePod req{r, 0x1234u + r};
      ASSERT_EQ(ipub.Publish(&req), UMX_OK);
      ASSERT_EQ(zsub.WaitForData(kTimeoutNs), UMX_OK);
      umx::SampleView rep;
      ASSERT_EQ(zsub.TryTakeView(&rep), UMX_OK);
      ASSERT_EQ(rep.size(), sizeof(WakePod));
      WakePod got{};
      std::memcpy(&got, rep.bytes(), sizeof(got));
      EXPECT_EQ(got.seq_no, r);
      EXPECT_EQ(got.magic, 0x1234u + r);
    }

    responder.join();
  }
}

TEST(UmxWakeTest, WaitAnyMixedInlineAndZeroCopyChannels) {
#if defined(__linux__) && UMX_ENABLE_SHM
  EXPECT_TRUE(umx::WakeSupportsNativeWaitv());
#endif

  umx::InlineRingConfig icfg{};
  icfg.payload_size = sizeof(WakePod);
  icfg.payload_align = alignof(WakePod);
  icfg.queue_depth = 4;
  icfg.scope = umx::Scope::kProcess;
  icfg.durability = umx::Durability::kVolatile;

  umx::ZeroCopyRingConfig zcfg{};
  zcfg.payload_align = 64;
  zcfg.queue_depth = 4;
  zcfg.arena_bytes = 4096;
  zcfg.scope = umx::Scope::kProcess;
  zcfg.durability = umx::Durability::kVolatile;

  umx::HeapRegion imem, zmem;
  ASSERT_EQ(imem.Allocate(umx::InlineRing::RequiredBytes(icfg), 64), UMX_OK);
  ASSERT_EQ(zmem.Allocate(umx::ZeroCopyRing::RequiredBytes(zcfg), 64), UMX_OK);

  umx::InlineRing iring;
  umx::ZeroCopyRing zring;
  ASSERT_EQ(iring.Init(imem.view(), icfg), UMX_OK);
  ASSERT_EQ(zring.Init(zmem.view(), zcfg), UMX_OK);

  umx::InlineWriter ipub;
  umx::InlineReader isub;
  umx::ZeroCopyWriter zpub;
  umx::ZeroCopyReader zsub;
  ASSERT_EQ(ipub.Bind(iring), UMX_OK);
  ASSERT_EQ(isub.Bind(iring), UMX_OK);
  ASSERT_EQ(zpub.Bind(zring), UMX_OK);
  ASSERT_EQ(zsub.Bind(zring), UMX_OK);

  const umx::WaitChannelItem items[2] = {isub.MakeWaitItem(),
                                         zsub.MakeWaitItem()};
  size_t ready_idx = 99u;

  // Quiet timeout check.
  EXPECT_EQ(umx::WaitAnyChannel(items, 2,
                                15LL * static_cast<int64_t>(umx::pal::kNsPerMs),
                                &ready_idx),
            UMX_ERR_TIMEOUT);

  std::thread sender([&] {
    ::usleep(12000);
    const uint32_t v = 777u;
    ASSERT_EQ(zpub.Publish(&v, sizeof(v)), UMX_OK);
    ::usleep(12000);
    const WakePod p{888u, 0xABCDu};
    ASSERT_EQ(ipub.Publish(&p), UMX_OK);
  });

  // First wakeup comes from channel 1 (ZeroCopyRing).
  ASSERT_EQ(umx::WaitAnyChannel(items, 2,
                                2LL * static_cast<int64_t>(umx::pal::kNsPerSec),
                                &ready_idx),
            UMX_OK);
  EXPECT_EQ(ready_idx, 1u);
  {
    umx::SampleView v;
    ASSERT_EQ(zsub.TryTakeView(&v), UMX_OK);
    uint32_t val = 0;
    std::memcpy(&val, v.bytes(), sizeof(val));
    EXPECT_EQ(val, 777u);
  }

  // Second wakeup comes from channel 0 (InlineRing).
  ASSERT_EQ(umx::WaitAnyChannel(items, 2,
                                2LL * static_cast<int64_t>(umx::pal::kNsPerSec),
                                &ready_idx),
            UMX_OK);
  EXPECT_EQ(ready_idx, 0u);
  {
    WakePod p{};
    ASSERT_EQ(isub.TryTake(&p), UMX_OK);
    EXPECT_EQ(p.seq_no, 888u);
  }

  sender.join();
}

#if UMX_ENABLE_SHM
TEST(UmxWakeTest, CrossProcessShmPingPongInlineAndZeroCopy) {
  const std::string domain = MakeWakeDomain("ipc");
  umx::ShmOpenOptions opts{};
  opts.domain = domain.c_str();
  (void)umx::ShmRegion::UnlinkTopic("/wake/req", opts);
  (void)umx::ShmRegion::UnlinkTopic("/wake/rep", opts);

  umx::InlineRingConfig icfg{};
  icfg.type_hash = 0x10203040u;
  icfg.payload_size = sizeof(WakePod);
  icfg.payload_align = alignof(WakePod);
  icfg.queue_depth = 8;
  icfg.scope = umx::Scope::kMachine;
  icfg.overflow = umx::OverflowPolicy::kRejectNew;
  icfg.durability = umx::Durability::kTransientLocal;
  const size_t req_bytes = umx::InlineRing::RequiredBytes(icfg);

  umx::ZeroCopyRingConfig zcfg{};
  zcfg.type_hash = 0x50607080u;
  zcfg.payload_align = 64;
  zcfg.queue_depth = 8;
  zcfg.arena_bytes = 8192;
  zcfg.scope = umx::Scope::kMachine;
  zcfg.overflow = umx::OverflowPolicy::kRejectNew;
  zcfg.durability = umx::Durability::kTransientLocal;
  const size_t rep_bytes = umx::ZeroCopyRing::RequiredBytes(zcfg);

  constexpr uint32_t kRounds = 60;
  const int64_t kTimeoutNs = 3LL * static_cast<int64_t>(umx::pal::kNsPerSec);

  {
    umx::ShmRegion req_shm, rep_shm;
    ASSERT_EQ(req_shm.OpenOrCreate("/wake/req", req_bytes, opts,
                                   &InitWakeInlineShm, &VerifyWakeInlineShm,
                                   &icfg),
              UMX_OK);
    ASSERT_EQ(rep_shm.OpenOrCreate("/wake/rep", rep_bytes, opts, &InitWakeZcShm,
                                   &VerifyWakeZcShm, &zcfg),
              UMX_OK);

    umx::InlineRing req_ring;
    umx::ZeroCopyRing rep_ring;
    ASSERT_EQ(req_ring.Attach(req_shm.view(), icfg), UMX_OK);
    ASSERT_EQ(rep_ring.Attach(rep_shm.view(), zcfg), UMX_OK);

    int ready_pipe[2]{-1, -1};
    ASSERT_EQ(::pipe(ready_pipe), 0);

    const pid_t child = ::fork();
    ASSERT_GE(child, 0);
    if (child == 0) {
      ::close(ready_pipe[0]);
      umx::ShmRegion c_req_shm, c_rep_shm;
      if (c_req_shm.OpenOrCreate("/wake/req", req_bytes, opts,
                                 &InitWakeInlineShm, &VerifyWakeInlineShm,
                                 &icfg) != UMX_OK) {
        ::_exit(1);
      }
      if (c_rep_shm.OpenOrCreate("/wake/rep", rep_bytes, opts, &InitWakeZcShm,
                                 &VerifyWakeZcShm, &zcfg) != UMX_OK) {
        ::_exit(2);
      }
      umx::InlineRing cr;
      umx::ZeroCopyRing zr;
      if (cr.Attach(c_req_shm.view(), icfg) != UMX_OK) ::_exit(3);
      if (zr.Attach(c_rep_shm.view(), zcfg) != UMX_OK) ::_exit(4);

      umx::InlineReader sub;
      umx::ZeroCopyWriter pub;
      if (sub.Bind(cr) != UMX_OK) ::_exit(5);
      if (pub.Bind(zr, 2u) != UMX_OK) ::_exit(6);

      char tok = 'G';
      (void)::write(ready_pipe[1], &tok, 1);
      ::close(ready_pipe[1]);

      for (uint32_t r = 0; r < kRounds; ++r) {
        if (sub.WaitForData(kTimeoutNs) != UMX_OK) ::_exit(10);
        WakePod p{};
        if (sub.TryTake(&p) != UMX_OK || p.seq_no != r) ::_exit(11);
        p.magic ^= 0x55AAu;
        if (pub.Publish(&p, sizeof(p)) != UMX_OK) ::_exit(12);
      }
      sub.Close();
      pub.Close();
      c_req_shm.Close();
      c_rep_shm.Close();
      ::_exit(0);
    }

    ::close(ready_pipe[1]);
    char tok = 0;
    ASSERT_EQ(::read(ready_pipe[0], &tok, 1), 1);
    ::close(ready_pipe[0]);

    umx::InlineWriter pub;
    umx::ZeroCopyReader sub;
    ASSERT_EQ(pub.Bind(req_ring, 1u), UMX_OK);
    ASSERT_EQ(sub.Bind(rep_ring), UMX_OK);

    // Pause briefly on round 0 so child actually enters kernel park (futex / os_sync).
    ::usleep(10000);
    for (uint32_t r = 0; r < kRounds; ++r) {
      const WakePod send_p{r, 0xAAAAu + r};
      ASSERT_EQ(pub.Publish(&send_p), UMX_OK);
      ASSERT_EQ(sub.WaitForData(kTimeoutNs), UMX_OK);
      umx::SampleView rep;
      ASSERT_EQ(sub.TryTakeView(&rep), UMX_OK);
      ASSERT_EQ(rep.size(), sizeof(WakePod));
      WakePod got{};
      std::memcpy(&got, rep.bytes(), sizeof(got));
      EXPECT_EQ(got.seq_no, r);
      EXPECT_EQ(got.magic, (0xAAAAu + r) ^ 0x55AAu);
    }

    int st = 0;
    ASSERT_EQ(::waitpid(child, &st, 0), child);
    EXPECT_TRUE(WIFEXITED(st) && WEXITSTATUS(st) == 0);

    pub.Close();
    sub.Close();
  }

  EXPECT_EQ(umx::ShmRegion::UnlinkTopic("/wake/req", opts), UMX_OK);
  EXPECT_EQ(umx::ShmRegion::UnlinkTopic("/wake/rep", opts), UMX_OK);
}

TEST(UmxWakeTest, CrossProcessWaitAnyMultiShmTopics) {
  const std::string domain = MakeWakeDomain("waitv");
  umx::ShmOpenOptions opts{};
  opts.domain = domain.c_str();
  (void)umx::ShmRegion::UnlinkTopic("/wake/ch_a", opts);
  (void)umx::ShmRegion::UnlinkTopic("/wake/ch_b", opts);

  umx::InlineRingConfig cfg{};
  cfg.type_hash = 0xAA11BB22u;
  cfg.payload_size = sizeof(WakePod);
  cfg.payload_align = alignof(WakePod);
  cfg.queue_depth = 4;
  cfg.scope = umx::Scope::kMachine;
  cfg.durability = umx::Durability::kVolatile;
  const size_t bytes = umx::InlineRing::RequiredBytes(cfg);

  {
    umx::ShmRegion shm_a, shm_b;
    ASSERT_EQ(shm_a.OpenOrCreate("/wake/ch_a", bytes, opts, &InitWakeInlineShm,
                                 &VerifyWakeInlineShm, &cfg),
              UMX_OK);
    ASSERT_EQ(shm_b.OpenOrCreate("/wake/ch_b", bytes, opts, &InitWakeInlineShm,
                                 &VerifyWakeInlineShm, &cfg),
              UMX_OK);

    umx::InlineRing ra, rb;
    ASSERT_EQ(ra.Attach(shm_a.view(), cfg), UMX_OK);
    ASSERT_EQ(rb.Attach(shm_b.view(), cfg), UMX_OK);

    umx::InlineReader sub_a, sub_b;
    ASSERT_EQ(sub_a.Bind(ra), UMX_OK);
    ASSERT_EQ(sub_b.Bind(rb), UMX_OK);

    const pid_t child = ::fork();
    ASSERT_GE(child, 0);
    if (child == 0) {
      umx::ShmRegion ca, cb;
      if (ca.OpenOrCreate("/wake/ch_a", bytes, opts, &InitWakeInlineShm,
                          &VerifyWakeInlineShm, &cfg) != UMX_OK ||
          cb.OpenOrCreate("/wake/ch_b", bytes, opts, &InitWakeInlineShm,
                          &VerifyWakeInlineShm, &cfg) != UMX_OK) {
        ::_exit(1);
      }
      umx::InlineRing cra, crb;
      if (cra.Attach(ca.view(), cfg) != UMX_OK ||
          crb.Attach(cb.view(), cfg) != UMX_OK) {
        ::_exit(2);
      }
      umx::InlineWriter wa, wb;
      if (wa.Bind(cra) != UMX_OK || wb.Bind(crb) != UMX_OK) ::_exit(3);

      ::usleep(15000);
      const WakePod pb{2u, 0xB00Bu};
      if (wb.Publish(&pb) != UMX_OK) ::_exit(4);
      ::usleep(15000);
      const WakePod pa{1u, 0xA00Au};
      if (wa.Publish(&pa) != UMX_OK) ::_exit(5);

      wa.Close();
      wb.Close();
      ca.Close();
      cb.Close();
      ::_exit(0);
    }

    const umx::WaitChannelItem items[2] = {sub_a.MakeWaitItem(),
                                           sub_b.MakeWaitItem()};
    const int64_t kTimeoutNs = 3LL * static_cast<int64_t>(umx::pal::kNsPerSec);
    size_t idx = 99u;

    ASSERT_EQ(umx::WaitAnyChannel(items, 2, kTimeoutNs, &idx), UMX_OK);
    EXPECT_EQ(idx, 1u);
    WakePod got{};
    ASSERT_EQ(sub_b.TryTake(&got), UMX_OK);
    EXPECT_EQ(got.magic, 0xB00Bu);

    ASSERT_EQ(umx::WaitAnyChannel(items, 2, kTimeoutNs, &idx), UMX_OK);
    EXPECT_EQ(idx, 0u);
    ASSERT_EQ(sub_a.TryTake(&got), UMX_OK);
    EXPECT_EQ(got.magic, 0xA00Au);

    int st = 0;
    ASSERT_EQ(::waitpid(child, &st, 0), child);
    EXPECT_TRUE(WIFEXITED(st) && WEXITSTATUS(st) == 0);

    sub_a.Close();
    sub_b.Close();
  }

  EXPECT_EQ(umx::ShmRegion::UnlinkTopic("/wake/ch_a", opts), UMX_OK);
  EXPECT_EQ(umx::ShmRegion::UnlinkTopic("/wake/ch_b", opts), UMX_OK);
}

TEST(UmxWakeTest, EintrSignalInterruptsWaitCleanly) {
  struct sigaction sa {};
  struct sigaction old_sa {};
  sa.sa_handler = &SigUsr1Handler;
  sigemptyset(&sa.sa_mask);
  sa.sa_flags = 0;  // Explicitly omit SA_RESTART so blocking syscall returns EINTR
  ASSERT_EQ(::sigaction(SIGUSR1, &sa, &old_sa), 0);
  g_sigusr1_hits.store(0u, std::memory_order_relaxed);

  umx::InlineRingConfig cfg{};
  cfg.payload_size = sizeof(WakePod);
  cfg.payload_align = alignof(WakePod);
  cfg.queue_depth = 4;
  cfg.scope = umx::Scope::kMachine;

  umx::HeapRegion mem;
  ASSERT_EQ(mem.Allocate(umx::InlineRing::RequiredBytes(cfg), 64), UMX_OK);
  umx::InlineRing ring;
  ASSERT_EQ(ring.Init(mem.view(), cfg), UMX_OK);

  umx::InlineReader reader;
  ASSERT_EQ(reader.Bind(ring), UMX_OK);

  std::atomic<umx_err> wait_res{UMX_OK};
  std::thread waiter([&] { wait_res.store(reader.WaitForData(-1)); });

  // Wait until waiter is actually parked inside the kernel wait syscall.
  while (ring.hot()->waiters.load(std::memory_order_acquire) == 0u) {
    umx::pal::ThreadYield();
  }
  ::usleep(10000);
  ASSERT_EQ(::pthread_kill(waiter.native_handle(), SIGUSR1), 0);

  waiter.join();
  ASSERT_EQ(::sigaction(SIGUSR1, &old_sa, nullptr), 0);

  EXPECT_GE(g_sigusr1_hits.load(std::memory_order_relaxed), 1u);
  EXPECT_EQ(wait_res.load(), UMX_ERR_CANCELED);
  EXPECT_EQ(ring.hot()->waiters.load(std::memory_order_acquire), 0u);
}
#endif
