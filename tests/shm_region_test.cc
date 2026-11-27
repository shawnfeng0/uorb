#include <umx/region.h>

#include <gtest/gtest.h>

#include <atomic>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <sys/mman.h>
#include <sys/wait.h>
#include <unistd.h>
#include <vector>

namespace {

constexpr uint32_t kTestMagic = 0x554D5831u;  // "UMX1"

struct TestShmHeader {
  std::atomic<uint32_t> magic;
  std::atomic<uint32_t> init_count;
  std::atomic<uint32_t> abandoned_takeovers;
  uint64_t payload_word;
};

std::string MakeTestDomain(const char *tag) {
  char buf[48];
  std::snprintf(buf, sizeof(buf), "t_%s_%d", tag, static_cast<int>(::getpid()));
  return buf;
}

umx_err InitTestHeader(void *addr, size_t size, bool was_abandoned, void * /*ctx*/) {
  if (size < sizeof(TestShmHeader)) {
    return UMX_ERR_INVALID;
  }
  auto *hdr = static_cast<TestShmHeader *>(addr);
  if (!was_abandoned) {
    hdr->init_count.store(1u, std::memory_order_relaxed);
    hdr->abandoned_takeovers.store(0u, std::memory_order_relaxed);
    hdr->payload_word = 0x1122334455667788ULL;
    hdr->magic.store(kTestMagic, std::memory_order_release);
  } else {
    if (hdr->magic.load(std::memory_order_acquire) != kTestMagic) {
      // Recreated after size mismatch on abandoned segment.
      hdr->init_count.store(1u, std::memory_order_relaxed);
      hdr->abandoned_takeovers.store(1u, std::memory_order_relaxed);
      hdr->payload_word = 0xAABBCCDDEEFF0011ULL;
      hdr->magic.store(kTestMagic, std::memory_order_release);
    } else {
      hdr->abandoned_takeovers.fetch_add(1u, std::memory_order_acq_rel);
    }
  }
  return UMX_OK;
}

umx_err VerifyTestHeader(const void *addr, size_t size, void * /*ctx*/) {
  if (size < sizeof(TestShmHeader)) {
    return UMX_ERR_CORRUPTED;
  }
  const auto *hdr = static_cast<const TestShmHeader *>(addr);
  if (hdr->magic.load(std::memory_order_acquire) != kTestMagic) {
    return UMX_ERR_CORRUPTED;
  }
  return UMX_OK;
}

}  // namespace

TEST(UmxShmRegionTest, ConcurrentMultiProcessOpenOrCreateIsRaceFree) {
  const std::string domain = MakeTestDomain("race");
  umx::ShmOpenOptions opts{};
  opts.domain = domain.c_str();
  (void)umx::ShmRegion::UnlinkTopic("/bench/concurrent", opts);

  // Shared anonymous mmap barrier so 8 forked processes hit OpenOrCreate simultaneously.
  struct ForkSync {
    std::atomic<int> ready{0};
    std::atomic<bool> go{false};
    std::atomic<int> creators{0};
    std::atomic<int> failures{0};
  };
  auto *sync = static_cast<ForkSync *>(::mmap(
      nullptr, sizeof(ForkSync), PROT_READ | PROT_WRITE,
      MAP_SHARED | MAP_ANONYMOUS, -1, 0));
  ASSERT_NE(sync, MAP_FAILED);
  new (sync) ForkSync();

  constexpr int kWorkers = 8;
  std::vector<pid_t> pids;
  for (int i = 0; i < kWorkers; ++i) {
    const pid_t pid = ::fork();
    ASSERT_GE(pid, 0);
    if (pid == 0) {
      sync->ready.fetch_add(1, std::memory_order_acq_rel);
      while (!sync->go.load(std::memory_order_acquire)) {
        umx::pal::CpuRelax();
      }

      umx::ShmRegion reg;
      umx::ShmOpenOutcome out{};
      const umx_err err = reg.OpenOrCreate(
          "/bench/concurrent", 4096, opts, &InitTestHeader, &VerifyTestHeader,
          nullptr, &out);
      if (err != UMX_OK) {
        sync->failures.fetch_add(1, std::memory_order_relaxed);
        ::_exit(2);
      }
      if (out.created) {
        sync->creators.fetch_add(1, std::memory_order_relaxed);
      }
      const auto *hdr = reinterpret_cast<const TestShmHeader *>(reg.data());
      if (hdr->magic.load(std::memory_order_acquire) != kTestMagic ||
          hdr->payload_word != 0x1122334455667788ULL) {
        sync->failures.fetch_add(1, std::memory_order_relaxed);
        ::_exit(3);
      }
      // Keep LOCK_SH alive briefly while peers also attach.
      ::usleep(15000);
      reg.Close();
      ::_exit(0);
    }
    pids.push_back(pid);
  }

  while (sync->ready.load(std::memory_order_acquire) < kWorkers) {
    umx::pal::ThreadYield();
  }
  sync->go.store(true, std::memory_order_release);

  for (pid_t pid : pids) {
    int status = 0;
    ASSERT_EQ(::waitpid(pid, &status, 0), pid);
    EXPECT_TRUE(WIFEXITED(status) && WEXITSTATUS(status) == 0);
  }

  EXPECT_EQ(sync->failures.load(), 0);
  EXPECT_EQ(sync->creators.load(), 1);

  ::munmap(sync, sizeof(ForkSync));
  EXPECT_EQ(umx::ShmRegion::UnlinkTopic("/bench/concurrent", opts), UMX_OK);
}

TEST(UmxShmRegionTest, SigkillCrashDetectionAndAbandonedRecovery) {
  const std::string domain = MakeTestDomain("kill");
  umx::ShmOpenOptions opts{};
  opts.domain = domain.c_str();
  (void)umx::ShmRegion::UnlinkTopic("/sensor/lidar", opts);

  int pipe_fds[2]{-1, -1};
  ASSERT_EQ(::pipe(pipe_fds), 0);

  const pid_t victim = ::fork();
  ASSERT_GE(victim, 0);
  if (victim == 0) {
    ::close(pipe_fds[0]);
    umx::ShmRegion reg;
    if (reg.OpenOrCreate("/sensor/lidar", 4096, opts, &InitTestHeader,
                         &VerifyTestHeader, nullptr) != UMX_OK) {
      ::_exit(1);
    }
    char ready_byte = 'R';
    (void)::write(pipe_fds[1], &ready_byte, 1);
    // Sleep holding LOCK_SH until SIGKILL arrives.
    for (;;) {
      ::pause();
    }
  }
  ::close(pipe_fds[1]);
  char token = 0;
  ASSERT_EQ(::read(pipe_fds[0], &token, 1), 1);
  ::close(pipe_fds[0]);

  // 1) While victim is alive holding LOCK_SH:
  //    - UnlinkTopic must refuse with UMX_ERR_BUSY.
  //    - Another opener attaches with was_abandoned == false, and size mismatch fails with UMX_ERR_EXIST.
  EXPECT_EQ(umx::ShmRegion::UnlinkTopic("/sensor/lidar", opts), UMX_ERR_BUSY);
  {
    umx::ShmRegion peer;
    umx::ShmOpenOutcome out{};
    ASSERT_EQ(peer.OpenOrCreate("/sensor/lidar", 4096, opts, &InitTestHeader,
                                &VerifyTestHeader, nullptr, &out),
              UMX_OK);
    EXPECT_FALSE(out.created);
    EXPECT_FALSE(out.was_abandoned);

    umx::ShmRegion bad_size;
    EXPECT_EQ(bad_size.OpenOrCreate("/sensor/lidar", 8192, opts, &InitTestHeader,
                                    &VerifyTestHeader, nullptr),
              UMX_ERR_EXIST);
  }

  // 2) Kill victim with SIGKILL; kernel immediately releases its LOCK_SH.
  ASSERT_EQ(::kill(victim, SIGKILL), 0);
  int status = 0;
  ASSERT_EQ(::waitpid(victim, &status, 0), victim);
  ASSERT_TRUE(WIFSIGNALED(status));

  // 3) Next opener detects was_abandoned == true and cleanly takes over!
  {
    umx::ShmRegion survivor;
    umx::ShmOpenOutcome out{};
    ASSERT_EQ(survivor.OpenOrCreate("/sensor/lidar", 4096, opts, &InitTestHeader,
                                    &VerifyTestHeader, nullptr, &out),
              UMX_OK);
    EXPECT_FALSE(out.created);
    EXPECT_TRUE(out.was_abandoned);
    const auto *hdr = reinterpret_cast<const TestShmHeader *>(survivor.data());
    EXPECT_EQ(hdr->abandoned_takeovers.load(std::memory_order_acquire), 1u);
  }

  // 4) Size-changed opener on an abandoned segment recreates in-place cleanly.
  {
    umx::ShmRegion resized;
    umx::ShmOpenOutcome out{};
    ASSERT_EQ(resized.OpenOrCreate("/sensor/lidar", 8192, opts, &InitTestHeader,
                                   &VerifyTestHeader, nullptr, &out),
              UMX_OK);
    EXPECT_TRUE(out.created);
    EXPECT_TRUE(out.was_abandoned);
    EXPECT_EQ(resized.size(), 8192u);
  }

  EXPECT_EQ(umx::ShmRegion::UnlinkTopic("/sensor/lidar", opts), UMX_OK);
  EXPECT_EQ(umx::ShmRegion::UnlinkTopic("/sensor/lidar", opts), UMX_ERR_NOT_FOUND);
}

#if defined(__linux__)
TEST(UmxShmRegionTest, PreallocationRejectsOutOfSpaceWithoutSigbus) {
  const std::string domain = MakeTestDomain("oom");
  umx::ShmOpenOptions opts{};
  opts.domain = domain.c_str();

  // Request 64 GiB on a 2 GiB /dev/shm tmpfs -> posix_fallocate must fail cleanly
  // with UMX_ERR_NO_MEM rather than succeeding lazily and crashing with SIGBUS.
  umx::ShmRegion huge;
  const size_t impossible_bytes = size_t{64} * 1024ULL * 1024ULL * 1024ULL;
  EXPECT_EQ(huge.OpenOrCreate("/video/huge", impossible_bytes, opts,
                              &InitTestHeader, &VerifyTestHeader, nullptr),
            UMX_ERR_NO_MEM);
  EXPECT_FALSE(huge.valid());
  (void)umx::ShmRegion::UnlinkTopic("/video/huge", opts);
}
#endif
