// Benchmark for DeviceMaster lock pressure.
//
// This file measures the throughput of concurrent GetDeviceNode,
// Publish and Copy operations and prints a summary so we have a
// baseline before considering lock-strategy changes (see TODO P3-8).
//
// Build:  included via tests/CMakeLists.txt (target umx_bench)
// Run:    cmake --build <bld> --target umx_bench && <bld>/tests/umx_bench
//         Optional: BENCH_THREADS=8 <bld>/tests/umx_bench

#include <umx_ev/umx_ev.h>
#include <umx/topics/umx_test.h>
#include <umx/umx.h>
#include <umx/umx.h>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

static bool g_csv_output = false;
static bool g_consume_all = false;

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

static double elapsed_ms(std::chrono::steady_clock::time_point t0) {
  return std::chrono::duration<double, std::milli>(
             std::chrono::steady_clock::now() - t0)
      .count();
}

static void print_header() {
  if (g_csv_output) return;
  printf("%-40s %10s %10s\n", "Benchmark", "Threads", "Mops/s");
  printf("%s\n", std::string(64, '-').c_str());
}

static void print_result(const char *name, int threads, long long ops,
                         double ms) {
  double mops = (double)ops / ms / 1000.0;
  if (g_csv_output) {
    printf("%s,%d,%.3f,%lld,%.3f\n", name, threads, mops, ops, ms);
    return;
  }
  printf("%-40s %10d %10.3f\n", name, threads, mops);
}

static void print_ready_hint(int width, long long loops, long long ready_total, double ms = 0.0) {
  if (g_csv_output || loops <= 0) return;
  const double avg_ready = static_cast<double>(ready_total) /
                           static_cast<double>(loops);
  const double drain_ratio = (static_cast<double>(width) > 0)
                                 ? (avg_ready / static_cast<double>(width)) * 100.0
                                 : 0.0;
  if (ms > 0.0 && ready_total > 0) {
    const double ns_per_event = (ms * 1e6) / static_cast<double>(ready_total);
    printf("  -> width=%d, avg_ready_per_loop=%.2f, drain_ratio=%.1f%%, queue_maint_cost=%.1f ns/event\n",
           width, avg_ready, drain_ratio, ns_per_event);
  } else {
    printf("  -> width=%d, avg_ready_per_loop=%.2f\n", width, avg_ready);
  }
}

static bool mode_enabled(const char *selected_mode, const char *mode) {
  return std::strcmp(selected_mode, "all") == 0 ||
         std::strcmp(selected_mode, mode) == 0;
}

static bool compare_poll_mode_enabled(const char *selected_mode) {
  return std::strcmp(selected_mode, "compare_poll") == 0;
}

// ---------------------------------------------------------------------------
// Benchmark body
// ---------------------------------------------------------------------------

// Worker that continuously calls umx_sub_create / check_update /
// umx_sub_destroy in a tight loop.
//
// The subscription path funnels through DeviceMaster::GetDeviceNode (via
// OpenDeviceNode) on every create call, giving a realistic lock-pressure
// measurement.

static void run_subscribe_lookup(int num_threads, int duration_ms) {
  // Pre-advertise so the node already exists (we're measuring lookup, not
  // creation).
  umx_pub_t pub = UMX_PUB_INITIALIZER;
  umx_pub_create_multi(&pub, UMX_ID(umx_test), nullptr);

  std::atomic<bool> running{true};
  std::atomic<long long> total_ops{0};

  auto worker = [&]() {
    long long ops = 0;
    while (running.load(std::memory_order_relaxed)) {
      umx_sub_t sub = UMX_SUB_INITIALIZER;
      umx_sub_create_multi(&sub, UMX_ID(umx_test), 0);
      umx_sub_check_update(sub);
      umx_sub_destroy(&sub);
      ++ops;
    }
    total_ops.fetch_add(ops, std::memory_order_relaxed);
  };

  std::vector<std::thread> threads;
  threads.reserve(num_threads);

  auto t0 = std::chrono::steady_clock::now();
  for (int i = 0; i < num_threads; ++i) threads.emplace_back(worker);

  std::this_thread::sleep_for(std::chrono::milliseconds(duration_ms));
  running = false;
  for (auto &t : threads) t.join();

  double ms = elapsed_ms(t0);
  print_result("subscribe lookup (create+check+destroy)", num_threads,
               total_ops.load(), ms);

  umx_pub_destroy(&pub);
}

// Pure publish throughput — all threads publish; no subscribers waiting.
static void run_publish(int num_threads, int duration_ms) {
  umx_pub_t pub = UMX_PUB_INITIALIZER;
  umx_pub_create_multi(&pub, UMX_ID(umx_test), nullptr);

  std::atomic<bool> running{true};
  std::atomic<long long> total_ops{0};

  auto worker = [&]() {
    umx_test_s msg{};
    long long ops = 0;
    while (running.load(std::memory_order_relaxed)) {
      umx_pub_publish(pub, &msg);
      ++ops;
    }
    total_ops.fetch_add(ops, std::memory_order_relaxed);
  };

  std::vector<std::thread> threads;
  threads.reserve(num_threads);

  auto t0 = std::chrono::steady_clock::now();
  for (int i = 0; i < num_threads; ++i) threads.emplace_back(worker);

  std::this_thread::sleep_for(std::chrono::milliseconds(duration_ms));
  running = false;
  for (auto &t : threads) t.join();

  double ms = elapsed_ms(t0);
  print_result("publish (N writers, 1 shared pub handle)", num_threads,
               total_ops.load(), ms);

  umx_pub_destroy(&pub);
}

// Mixed: half threads publish, half subscribe and copy.
static void run_mixed(int num_threads, int duration_ms) {
  umx_pub_t pub = UMX_PUB_INITIALIZER;
  umx_pub_create_multi(&pub, UMX_ID(umx_test), nullptr);

  std::atomic<bool> running{true};
  std::atomic<long long> pub_ops{0};
  std::atomic<long long> sub_ops{0};

  int pub_threads = std::max(1, num_threads / 2);
  int sub_threads = num_threads - pub_threads;

  auto pub_worker = [&]() {
    umx_test_s msg{};
    long long ops = 0;
    while (running.load(std::memory_order_relaxed)) {
      umx_pub_publish(pub, &msg);
      ++ops;
    }
    pub_ops.fetch_add(ops, std::memory_order_relaxed);
  };

  auto sub_worker = [&]() {
    umx_sub_t sub = UMX_SUB_INITIALIZER;
    umx_sub_create_multi(&sub, UMX_ID(umx_test), 0);
    umx_test_s msg{};
    long long ops = 0;
    while (running.load(std::memory_order_relaxed)) {
      umx_sub_copy(sub, &msg);
      ++ops;
    }
    sub_ops.fetch_add(ops, std::memory_order_relaxed);
    umx_sub_destroy(&sub);
  };

  std::vector<std::thread> threads;
  threads.reserve(num_threads);

  auto t0 = std::chrono::steady_clock::now();
  for (int i = 0; i < pub_threads; ++i) threads.emplace_back(pub_worker);
  for (int i = 0; i < sub_threads; ++i) threads.emplace_back(sub_worker);

  std::this_thread::sleep_for(std::chrono::milliseconds(duration_ms));
  running = false;
  for (auto &t : threads) t.join();

  double ms = elapsed_ms(t0);
  print_result("mixed pub+sub copy", num_threads,
               pub_ops.load() + sub_ops.load(), ms);

  umx_pub_destroy(&pub);
}

// umx_umx_ev_base throughput on many subscriptions with timeout=0.
static void run_umx_ev_poll_many_subs(
    int num_subs, int duration_ms,
    const char *label = "umx_ev_poll timeout=0 (many subs)") {
  umx_pub_t pub = UMX_PUB_INITIALIZER;
  umx_pub_create_multi(&pub, UMX_ID(umx_test), nullptr);
  umx_ev_t poll = UMX_EV_INITIALIZER;
  umx_ev_create(&poll);

  std::vector<umx_sub_t> subs(num_subs, UMX_SUB_INITIALIZER);
  std::vector<umx_ev_source_t> sources(num_subs, UMX_EV_SOURCE_INITIALIZER);

  for (int i = 0; i < num_subs; ++i) {
    umx_sub_create_multi(&subs[i], UMX_ID(umx_test), 0);
    sources[i] = umx_sub_event_source(subs[i]);
    umx_ev_add(&poll, &sources[i], 0);
  }

  umx_test_s msg{};
  umx_pub_publish(pub, &msg);

  std::vector<umx_ev_source_t> ready(num_subs, UMX_EV_SOURCE_INITIALIZER);
  const auto t0 = std::chrono::steady_clock::now();
  long long loops = 0;
  long long ready_total = 0;
  while (elapsed_ms(t0) < duration_ms) {
    const int n = umx_ev_loop(&poll, ready.data(), num_subs, 0);
    if (n > 0) {
      if (g_consume_all) {
        for (int i = 0; i < n; ++i) {
          for (int j = 0; j < num_subs; ++j) {
            if (ready[i]._handle == sources[j]._handle) {
              umx_sub_copy(subs[j], &msg);
              break;
            }
          }
        }
      } else {
        umx_sub_copy(subs[0], &msg);
      }
      umx_pub_publish(pub, &msg);
      ++loops;
      ready_total += n;
    }
  }

  const double ms = elapsed_ms(t0);
  print_result(label, num_subs, loops, ms);
  print_ready_hint(num_subs, loops, ready_total, ms);

  for (int i = 0; i < num_subs; ++i) {
    umx_ev_remove(&poll, &sources[i]);
    umx_sub_destroy(&subs[i]);
  }
  umx_ev_destroy(&poll);
  umx_pub_destroy(&pub);
}

// Blocking umx_ev_poll: publisher thread publishes, consumer blocks on wait.
static void run_umx_ev_poll_blocking(int num_subs, int duration_ms) {
  umx_pub_t pub = UMX_PUB_INITIALIZER;
  umx_pub_create_multi(&pub, UMX_ID(umx_test), nullptr);
  umx_ev_t poll = UMX_EV_INITIALIZER;
  umx_ev_create(&poll);

  std::vector<umx_sub_t> subs(num_subs, UMX_SUB_INITIALIZER);
  std::vector<umx_ev_source_t> sources(num_subs, UMX_EV_SOURCE_INITIALIZER);
  for (int i = 0; i < num_subs; ++i) {
    umx_sub_create_multi(&subs[i], UMX_ID(umx_test), 0);
    sources[i] = umx_sub_event_source(subs[i]);
    umx_ev_add(&poll, &sources[i], 0);
  }

  // Drain initial state.
  umx_test_s msg{};
  umx_pub_publish(pub, &msg);
  std::vector<umx_ev_source_t> ready(num_subs, UMX_EV_SOURCE_INITIALIZER);
  umx_ev_loop(&poll, ready.data(), num_subs, 0);
  for (int i = 0; i < num_subs; ++i) umx_sub_copy(subs[i], &msg);

  std::atomic<bool> running{true};

  std::thread publisher([&]() {
    umx_test_s m{};
    while (running.load(std::memory_order_relaxed)) {
      m.val++;
      umx_pub_publish(pub, &m);
      std::this_thread::yield();
    }
  });

  const auto t0 = std::chrono::steady_clock::now();
  long long loops = 0;
  while (elapsed_ms(t0) < duration_ms) {
    const int n = umx_ev_loop(&poll, ready.data(), num_subs, 100);
    if (n > 0) {
      for (int i = 0; i < n; ++i) {
        for (int j = 0; j < num_subs; ++j) {
          if (ready[i]._handle == sources[j]._handle) {
            umx_sub_copy(subs[j], &msg);
            break;
          }
        }
      }
      ++loops;
    }
  }

  running = false;
  publisher.join();
  print_result("blocking umx_ev_poll (pub+wait+copy)", num_subs, loops,
               elapsed_ms(t0));

  for (int i = 0; i < num_subs; ++i) {
    umx_ev_remove(&poll, &sources[i]);
    umx_sub_destroy(&subs[i]);
  }
  umx_ev_destroy(&poll);
  umx_pub_destroy(&pub);
}

// ---------------------------------------------------------------------------
// main
// ---------------------------------------------------------------------------

int main() {
  const char *env_mode = std::getenv("BENCH_MODE");
  const char *mode = env_mode ? env_mode : "all";
  const char *env_threads = std::getenv("BENCH_THREADS");
  const int max_threads = env_threads ? std::atoi(env_threads)
                                      : (int)std::thread::hardware_concurrency();
  const char *env_duration = std::getenv("BENCH_DURATION_MS");
  const int duration_ms = env_duration ? std::atoi(env_duration) : 500;
  const char *env_csv = std::getenv("BENCH_CSV");
  g_csv_output = env_csv && std::strcmp(env_csv, "0") != 0;
  const char *env_consume_all = std::getenv("BENCH_CONSUME_ALL");
  g_consume_all = env_consume_all && std::strcmp(env_consume_all, "0") != 0;

  if (g_csv_output) {
    printf("benchmark,threads,mops,ops,elapsed_ms\n");
  } else {
    printf("UMX DeviceMaster benchmark  (hardware_concurrency=%u)\n",
           std::thread::hardware_concurrency());
    printf("mode=%s, duration=%dms per scenario, consume_all=%d\n\n",
           mode, duration_ms, g_consume_all ? 1 : 0);
  }

  if (mode_enabled(mode, "lookup")) {
    print_header();
    for (int t : {1, 2, 4, max_threads}) {
      if (t < 1 || t > max_threads) continue;
      run_subscribe_lookup(t, duration_ms);
    }
  }

  if (mode_enabled(mode, "publish")) {
    if (!g_csv_output) printf("\n");
    print_header();
    for (int t : {1, 2, 4, max_threads}) {
      if (t < 1 || t > max_threads) continue;
      run_publish(t, duration_ms);
    }
  }

  if (mode_enabled(mode, "mixed")) {
    if (!g_csv_output) printf("\n");
    print_header();
    for (int t : {2, 4, max_threads}) {
      if (t < 2 || t > max_threads) continue;
      run_mixed(t, duration_ms);
    }
  }

  if (mode_enabled(mode, "umx_ev_poll")) {
    if (!g_csv_output) printf("\n");
    print_header();
    for (int subs : {1, 8, 32, 128}) {
      run_umx_ev_poll_many_subs(subs, duration_ms);
    }
  }

  if (compare_poll_mode_enabled(mode)) {
    if (!g_csv_output) {
      printf("\n");
      printf("Poll path comparison on identical sizes\n");
    }
    print_header();
    for (int n : {1, 8, 32, 128}) {
      run_umx_ev_poll_many_subs(n, duration_ms,
                               "compare_poll/umx_ev_poll timeout=0");
    }
  }

  if (mode_enabled(mode, "blocking")) {
    if (!g_csv_output) {
      printf("\n");
      printf("Blocking poll comparison (publisher thread + blocking wait)\n");
    }
    print_header();
    for (int n : {1, 8, 32, 128}) {
      run_umx_ev_poll_blocking(n, duration_ms);
    }
  }

  return 0;
}

