/**
 * @file cli_test.cc
 * End-to-end integration test for `umx-cli` (REQ-CLI-01):
 *   - list, info, hz, echo (--hex & --ascii), and clean (flock orphan-only!)
 */

#include <gtest/gtest.h>

#include <umx/node.h>
#include <umx/region.h>
#include <umx/topic.h>
#include <umx_pal/pal.h>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <sys/stat.h>
#include <sys/wait.h>
#include <thread>
#include <unistd.h>

#if UMX_ENABLE_SHM && defined(UMX_CLI_BIN_PATH)

namespace {

struct CliSample {
  char text[16];
  uint32_t seq;
};
UMX_ASSERT_WIRE_POD(CliSample, 20);

std::string RunCmdCapture(const std::string &cmd, int *exit_code_out) {
  FILE *fp = ::popen(cmd.c_str(), "r");
  if (!fp) {
    if (exit_code_out) *exit_code_out = -1;
    return "";
  }
  std::string out;
  char buf[512];
  while (size_t n = std::fread(buf, 1u, sizeof(buf), fp)) {
    out.append(buf, n);
  }
  const int st = ::pclose(fp);
  if (exit_code_out) {
    *exit_code_out = WIFEXITED(st) ? WEXITSTATUS(st) : -1;
  }
  return out;
}

TEST(UmxCliTest, ListInfoHzEchoAndSafeFlockClean) {
  char tmp_dir[] = "/tmp/umx_cli_test_XXXXXX";
  ASSERT_NE(::mkdtemp(tmp_dir), nullptr);

  struct Cleanup {
    std::string d;
    ~Cleanup() {
      std::string rm = "rm -rf '" + d + "'";
      const int rc = std::system(rm.c_str());
      (void)rc;
    }
  } cleanup{tmp_dir};

  const std::string domain = "cli_dom";
  umx::NodeOptions nopts{};
  nopts.domain = domain.c_str();
  nopts.shm_dir = tmp_dir;

  // 1) Create an ORPHAN topic in a short-lived child process that exits cleanly,
  //    leaving its .shm file behind with zero holders of flock(LOCK_SH).
  umx::TopicQos qos{};
  qos.queue_depth = 8u;
  qos.scope = umx::Scope::kMachine;
  qos.durability = umx::Durability::kTransientLocal;
  umx::Topic<CliSample> orphan_topic("/cli/orphan", qos);
  umx::Topic<CliSample> live_topic("/cli/live", qos);

  {
    pid_t pid = ::fork();
    ASSERT_GE(pid, 0);
    if (pid == 0) {
      umx::Node child(nopts);
      auto pub = child.Advertise(orphan_topic);
      if (!pub) _exit(1);
      CliSample s{"ORPHAN", 1u};
      pub.Publish(s);
      _exit(0);
    }
    int st = 0;
    ASSERT_EQ(::waitpid(pid, &st, 0), pid);
    ASSERT_TRUE(WIFEXITED(st) && WEXITSTATUS(st) == 0);
  }

  // 2) Keep `/cli/live` open and publishing in this process!
  umx::Node live_node(nopts);
  ASSERT_TRUE(live_node);
  auto live_pub = live_node.Advertise(live_topic);
  ASSERT_TRUE(live_pub);

  CliSample init_s{"HELLO_CLI", 1u};
  ASSERT_EQ(live_pub.Publish(init_s, 12345ULL), UMX_OK);

  const std::string base =
      std::string("'") + UMX_CLI_BIN_PATH + "' --shm-dir '" + tmp_dir +
      "' -d '" + domain + "' ";

  // Test `list`
  int ec = -1;
  std::string out = RunCmdCapture(base + "list /cli", &ec);
  EXPECT_EQ(ec, 0);
  EXPECT_NE(out.find("/cli/live"), std::string::npos) << out;

  // Test `info`
  out = RunCmdCapture(base + "info /cli/live", &ec);
  EXPECT_EQ(ec, 0);
  EXPECT_NE(out.find("Mode:            Inline"), std::string::npos) << out;
  EXPECT_NE(out.find("QueueDepth:      8"), std::string::npos) << out;
  EXPECT_NE(out.find("PayloadSize:     20 bytes"), std::string::npos) << out;

  // Test `echo --ascii --earliest -n 1` and `--hex --earliest -n 1`
  out = RunCmdCapture(base + "echo /cli/live --ascii --earliest -n 1 --timeout 1000", &ec);
  EXPECT_EQ(ec, 0);
  EXPECT_NE(out.find("HELLO_CLI"), std::string::npos) << out;

  out = RunCmdCapture(base + "echo /cli/live --hex --earliest -n 1 --timeout 1000", &ec);
  EXPECT_EQ(ec, 0);
  EXPECT_NE(out.find("48 45 4c 4c 4f"), std::string::npos) << out;  // "HELLO"

  // Test `hz` while background thread publishes at ~100 Hz
  std::atomic<bool> stop_pub{false};
  std::thread pub_thread([&] {
    uint32_t seq = 2u;
    while (!stop_pub.load(std::memory_order_acquire)) {
      CliSample s{"TICK", seq++};
      live_pub.Publish(s);
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
  });
  out = RunCmdCapture(base + "hz /cli/live --window 0.25", &ec);
  stop_pub.store(true, std::memory_order_release);
  pub_thread.join();
  EXPECT_EQ(ec, 0);
  EXPECT_NE(out.find("topic=/cli/live"), std::string::npos) << out;
  EXPECT_NE(out.find("Hz"), std::string::npos) << out;

  // Test `clean`: MUST remove `/cli/orphan` and MUST preserve active `/cli/live`!
  char orphan_path[umx::kMaxShmPathLength];
  char live_path[umx::kMaxShmPathLength];
  umx::ShmOpenOptions sopts{};
  sopts.domain = domain.c_str();
  sopts.base_dir = tmp_dir;
  ASSERT_EQ(umx::ShmRegion::ResolveTopicPath("/cli/orphan", sopts, orphan_path,
                                             sizeof(orphan_path)),
            UMX_OK);
  ASSERT_EQ(umx::ShmRegion::ResolveTopicPath("/cli/live", sopts, live_path,
                                             sizeof(live_path)),
            UMX_OK);

  struct stat st {};
  ASSERT_EQ(::stat(orphan_path, &st), 0);
  ASSERT_EQ(::stat(live_path, &st), 0);

  out = RunCmdCapture(base + "clean", &ec);
  EXPECT_EQ(ec, 0);
  EXPECT_NE(out.find("cleaned=1 active_skipped=1"), std::string::npos) << out;
  EXPECT_NE(::stat(orphan_path, &st), 0);  // Orphan removed!
  EXPECT_EQ(::stat(live_path, &st), 0);    // Live topic untouched!
}

}  // namespace

#endif
