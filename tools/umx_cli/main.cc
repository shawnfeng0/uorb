/**
 * @file main.cc
 * Non-intrusive SHM diagnostic CLI for UMX (`umx-cli`, REQ-CLI-01).
 *
 * Subcommands:
 *   umx-cli [-d <domain>] [--shm-dir <dir>] list [prefix]
 *   umx-cli [-d <domain>] [--shm-dir <dir>] info <topic>
 *   umx-cli [-d <domain>] [--shm-dir <dir>] hz <topic> [--window <sec>] [--count <n>]
 *   umx-cli [-d <domain>] [--shm-dir <dir>] echo <topic> [--hex|--ascii] [-n <count>] [--earliest] [--timeout <ms>]
 *   umx-cli [-d <domain>] [--shm-dir <dir>] clean [--dry-run]
 *
 * Strictly zero business headers required; always subscribes with
 * `DeliveryMode::kBestEffort` so inspecting live channels NEVER applies
 * backpressure or blocks business processes.
 */

#include <umx/channel_header.h>
#include <umx/node.h>
#include <umx/region.h>
#include <umx_pal/pal.h>

#include <atomic>
#include <cctype>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <string>
#include <sys/file.h>
#include <sys/stat.h>
#include <unistd.h>
#include <vector>

namespace {

std::atomic<bool> g_stop{false};

void OnSignal(int /*sig*/) { g_stop.store(true, std::memory_order_release); }

const char *ModeStr(umx::ChannelMode m) {
  switch (m) {
    case umx::ChannelMode::kInline: return "Inline";
    case umx::ChannelMode::kZeroCopy: return "ZeroCopy";
    case umx::ChannelMode::kFramePool: return "FramePool";
  }
  return "Unknown";
}

const char *ScopeStr(umx::Scope s) {
  switch (s) {
    case umx::Scope::kProcess: return "Process";
    case umx::Scope::kMachine: return "Machine";
    case umx::Scope::kExportable: return "Exportable";
  }
  return "Unknown";
}

const char *EncodingStr(umx::Encoding e) {
  switch (e) {
    case umx::Encoding::kRawPod: return "RawPod";
    case umx::Encoding::kRawBytes: return "RawBytes";
    case umx::Encoding::kFlatBuffers: return "FlatBuffers";
    case umx::Encoding::kProtobuf: return "Protobuf";
    case umx::Encoding::kUmxPod: return "UmxPod";
  }
  return "Unknown";
}

const char *OverflowStr(umx::OverflowPolicy o) {
  return (o == umx::OverflowPolicy::kRejectNew) ? "RejectNew"
                                                : "OverwriteOldest";
}

const char *DurabilityStr(umx::Durability d) {
  return (d == umx::Durability::kTransientLocal) ? "TransientLocal"
                                                  : "Volatile";
}

const char *RetentionStr(umx::RetentionPolicy r) {
  return (r == umx::RetentionPolicy::kAtLeastOneConsumed)
             ? "AtLeastOneConsumed"
             : "Default";
}

void PrintUsage() {
  std::printf(
      "Usage: umx-cli [-d <domain>] [--shm-dir <dir>] <command> [args...]\n"
      "\n"
      "Commands:\n"
      "  list [prefix]                                  List active SHM topics\n"
      "  info <topic>                                   Show topic contract & live counters\n"
      "  hz <topic> [--window <sec>] [--count <n>]      Measure topic publish frequency\n"
      "  echo <topic> [--hex|--ascii] [-n <count>] [--earliest] [--timeout <ms>]\n"
      "                                                 Stream raw samples non-intrusively\n"
      "  clean [--dry-run]                              Remove orphaned .shm files (flock)\n");
}

int CmdList(umx::Node &node, int argc, char **argv) {
  const char *prefix = (argc >= 1) ? argv[0] : "/";
  std::vector<umx::TopicInfo> topics;
  auto cb = [](const umx::TopicInfo *info, void *ctx) -> bool {
    if (info && ctx) {
      static_cast<std::vector<umx::TopicInfo> *>(ctx)->push_back(*info);
    }
    return true;
  };
  const umx_err rc = node.ListTopics(prefix, cb, &topics);
  if (rc != UMX_OK) {
    std::fprintf(stderr, "error: ListTopics failed (%d)\n",
                 static_cast<int>(rc));
    return 1;
  }

  std::printf("%-32s %-10s %-10s %-11s %-8s %-6s %-4s %-4s %-10s\n", "TOPIC",
              "MODE", "SCOPE", "ENCODING", "SIZE", "DEPTH", "PUBS", "SUBS",
              "TYPE_HASH");
  for (const auto &t : topics) {
    std::printf("%-32s %-10s %-10s %-11s %-8u %-6u %-4u %-4u 0x%08x\n",
                t.topic, ModeStr(t.mode), ScopeStr(t.scope),
                EncodingStr(t.encoding), t.payload_size, t.queue_depth,
                t.active_pubs, t.active_subs, t.type_hash);
  }
  std::printf("Total: %zu topic(s)\n", topics.size());
  return 0;
}

int CmdInfo(umx::Node &node, const umx::NodeOptions &nopts, int argc,
            char **argv) {
  if (argc < 1) {
    std::fprintf(stderr, "error: info requires <topic>\n");
    return 2;
  }
  const char *topic = argv[0];

  umx::ShmOpenOptions sopts{};
  sopts.domain = nopts.domain;
  sopts.base_dir = nopts.shm_dir;
  umx::ShmRegion shm;
  const umx_err orc = shm.OpenExisting(topic, sopts);
  if (orc != UMX_OK) {
    std::fprintf(stderr, "error: topic '%s' not found (%d)\n", topic,
                 static_cast<int>(orc));
    return 1;
  }
  if (shm.size() < 256u) {
    std::fprintf(stderr, "error: topic '%s' SHM region too small\n", topic);
    return 1;
  }

  const auto *contract =
      reinterpret_cast<const umx::ChannelContractHeader *>(shm.data());
  const auto *hot =
      reinterpret_cast<const umx::ChannelHotHeader *>(shm.data() + 128u);
  if (contract->magic != umx::kChannelMagic) {
    std::fprintf(stderr, "error: topic '%s' has invalid magic 0x%08x\n", topic,
                 contract->magic);
    return 1;
  }

  std::printf("Topic:           %s\n", topic);
  std::printf("Domain:          %s\n", node.domain());
  std::printf("ShmPath:         %s (%zu bytes)\n", shm.path(), shm.size());
  std::printf("ProtocolVersion: %u\n", contract->protocol_version);
  std::printf("Mode:            %s\n",
              ModeStr(static_cast<umx::ChannelMode>(contract->channel_mode)));
  std::printf("Scope:           %s\n",
              ScopeStr(static_cast<umx::Scope>(contract->scope)));
  std::printf("Encoding:        %s\n",
              EncodingStr(static_cast<umx::Encoding>(contract->encoding)));
  std::printf(
      "Overflow:        %s\n",
      OverflowStr(static_cast<umx::OverflowPolicy>(contract->overflow_policy)));
  std::printf("Durability:      %s\n",
              DurabilityStr(static_cast<umx::Durability>(contract->durability)));
  std::printf(
      "Retention:       %s\n",
      RetentionStr(static_cast<umx::RetentionPolicy>(contract->retention_policy)));
  std::printf("TypeHash:        0x%08x\n", contract->type_hash);
  std::printf("PayloadSize:     %u bytes (align %u)\n", contract->payload_size,
              contract->payload_align);
  std::printf("QueueDepth:      %u\n", contract->queue_depth);
  std::printf("ActivePubs:      %u\n",
              hot->active_pubs.load(std::memory_order_acquire));
  std::printf("ActiveSubs:      %u\n",
              hot->active_subs.load(std::memory_order_acquire));
  std::printf("PublishedCount:  %u\n",
              hot->published_count.load(std::memory_order_acquire));
  std::printf("Epoch:           %u\n",
              hot->epoch.load(std::memory_order_acquire));
  std::printf("Waiters:         %u\n",
              hot->waiters.load(std::memory_order_acquire));
  return 0;
}

int CmdHz(umx::Node &node, int argc, char **argv) {
  if (argc < 1) {
    std::fprintf(stderr, "error: hz requires <topic>\n");
    return 2;
  }
  const char *topic = argv[0];
  double window_sec = 2.0;
  uint64_t max_count = 0u;
  for (int i = 1; i < argc; ++i) {
    if (std::strcmp(argv[i], "--window") == 0 && i + 1 < argc) {
      window_sec = std::atof(argv[++i]);
    } else if ((std::strcmp(argv[i], "--count") == 0 ||
                std::strcmp(argv[i], "-n") == 0) &&
               i + 1 < argc) {
      max_count = static_cast<uint64_t>(std::strtoull(argv[++i], nullptr, 10));
    }
  }
  if (window_sec <= 0.0) window_sec = 1.0;

  umx::SubscribeOptions sopts{};
  sopts.consume = umx::ConsumePolicy::kSequential;
  sopts.delivery = umx::DeliveryMode::kBestEffort;  // Non-intrusive!
  sopts.start_pos = umx::StartPosition::kFromCurrent;

  auto sub = node.SubscribeRaw(topic, sopts);
  if (!sub) {
    std::fprintf(stderr, "error: failed to subscribe '%s' (%d)\n", topic,
                 static_cast<int>(sub.error()));
    return 1;
  }

  std::vector<uint8_t> buf(4096u);
  const uint64_t start_ns = umx::pal::MonotonicTimeNs();
  const uint64_t end_ns =
      start_ns + static_cast<uint64_t>(window_sec * 1e9);

  uint64_t samples = 0u;
  uint64_t first_rx_ns = 0u;
  uint64_t prev_rx_ns = 0u;
  uint64_t min_dt_ns = UINT64_MAX;
  uint64_t max_dt_ns = 0u;
  uint64_t sum_dt_ns = 0u;

  while (!g_stop.load(std::memory_order_acquire)) {
    const uint64_t now = umx::pal::MonotonicTimeNs();
    if (now >= end_ns) break;
    if (max_count > 0u && samples >= max_count) break;

    const int64_t rem = static_cast<int64_t>(end_ns - now);
    const int64_t slice =
        (rem > 50'000'000LL) ? 50'000'000LL : rem;

    umx::SampleMeta meta{};
    umx_err rc = sub.Take(buf.data(), static_cast<uint32_t>(buf.size()), slice,
                          &meta, &g_stop);
    if (rc == UMX_ERR_NO_MEM && meta.payload_len > buf.size()) {
      buf.resize(meta.payload_len);
      rc = sub.TryTake(buf.data(), static_cast<uint32_t>(buf.size()), &meta);
    }
    if (rc == UMX_OK) {
      const uint64_t rx_ns = umx::pal::MonotonicTimeNs();
      if (samples == 0u) {
        first_rx_ns = rx_ns;
      } else {
        const uint64_t dt = (rx_ns >= prev_rx_ns) ? (rx_ns - prev_rx_ns) : 0u;
        if (dt < min_dt_ns) min_dt_ns = dt;
        if (dt > max_dt_ns) max_dt_ns = dt;
        sum_dt_ns += dt;
      }
      prev_rx_ns = rx_ns;
      ++samples;
    } else if (rc == UMX_ERR_CANCELED) {
      break;
    }
  }

  const uint64_t elapsed_ns = umx::pal::MonotonicTimeNs() - start_ns;
  const double elapsed_s = static_cast<double>(elapsed_ns) / 1e9;
  const double hz =
      (samples >= 2u && prev_rx_ns > first_rx_ns)
          ? (static_cast<double>(samples - 1u) /
             (static_cast<double>(prev_rx_ns - first_rx_ns) / 1e9))
          : (elapsed_s > 0.0 ? static_cast<double>(samples) / elapsed_s : 0.0);

  std::printf("topic=%s samples=%llu rate=%.2f Hz", topic,
              static_cast<unsigned long long>(samples), hz);
  if (samples >= 2u) {
    const double avg_ms =
        (static_cast<double>(sum_dt_ns) / static_cast<double>(samples - 1u)) /
        1e6;
    std::printf(" avg_dt=%.3f ms min_dt=%.3f ms max_dt=%.3f ms", avg_ms,
                static_cast<double>(min_dt_ns) / 1e6,
                static_cast<double>(max_dt_ns) / 1e6);
  }
  std::printf(" dropped=%llu\n",
              static_cast<unsigned long long>(sub.dropped_count()));
  return 0;
}

void PrintHexDump(const uint8_t *data, uint32_t len) {
  for (uint32_t off = 0u; off < len; off += 16u) {
    std::printf("  %04x: ", off);
    for (uint32_t i = 0u; i < 16u; ++i) {
      if (off + i < len) {
        std::printf("%02x ", data[off + i]);
      } else {
        std::printf("   ");
      }
    }
    std::printf(" |");
    for (uint32_t i = 0u; i < 16u && off + i < len; ++i) {
      const unsigned char c = data[off + i];
      std::putchar(std::isprint(c) ? static_cast<int>(c) : '.');
    }
    std::printf("|\n");
  }
}

void PrintAsciiDump(const uint8_t *data, uint32_t len) {
  std::printf("  \"");
  for (uint32_t i = 0u; i < len; ++i) {
    const unsigned char c = data[i];
    if (c == '\0') break;
    if (std::isprint(c)) {
      std::putchar(static_cast<int>(c));
    } else if (c == '\n') {
      std::printf("\\n");
    } else if (c == '\r') {
      std::printf("\\r");
    } else if (c == '\t') {
      std::printf("\\t");
    } else {
      std::printf("\\x%02x", c);
    }
  }
  std::printf("\"\n");
}

int CmdEcho(umx::Node &node, int argc, char **argv) {
  if (argc < 1) {
    std::fprintf(stderr, "error: echo requires <topic>\n");
    return 2;
  }
  const char *topic = argv[0];
  bool ascii_mode = false;
  bool from_earliest = false;
  uint64_t max_count = 0u;
  int64_t timeout_ms = -1;

  for (int i = 1; i < argc; ++i) {
    if (std::strcmp(argv[i], "--ascii") == 0) {
      ascii_mode = true;
    } else if (std::strcmp(argv[i], "--hex") == 0) {
      ascii_mode = false;
    } else if (std::strcmp(argv[i], "--earliest") == 0) {
      from_earliest = true;
    } else if ((std::strcmp(argv[i], "-n") == 0 ||
                std::strcmp(argv[i], "--count") == 0) &&
               i + 1 < argc) {
      max_count = static_cast<uint64_t>(std::strtoull(argv[++i], nullptr, 10));
    } else if (std::strcmp(argv[i], "--timeout") == 0 && i + 1 < argc) {
      timeout_ms = std::strtoll(argv[++i], nullptr, 10);
    }
  }

  umx::SubscribeOptions sopts{};
  sopts.consume = umx::ConsumePolicy::kSequential;
  sopts.delivery = umx::DeliveryMode::kBestEffort;  // Non-intrusive!
  sopts.start_pos = from_earliest ? umx::StartPosition::kFromEarliest
                                  : umx::StartPosition::kFromCurrent;

  auto sub = node.SubscribeRaw(topic, sopts);
  if (!sub) {
    std::fprintf(stderr, "error: failed to subscribe '%s' (%d)\n", topic,
                 static_cast<int>(sub.error()));
    return 1;
  }

  std::vector<uint8_t> buf(4096u);
  const uint64_t start_ns = umx::pal::MonotonicTimeNs();
  const uint64_t deadline_ns =
      (timeout_ms >= 0)
          ? (start_ns + static_cast<uint64_t>(timeout_ms) * umx::pal::kNsPerMs)
          : UINT64_MAX;

  uint64_t printed = 0u;
  while (!g_stop.load(std::memory_order_acquire)) {
    if (max_count > 0u && printed >= max_count) break;
    int64_t wait_ns = 100'000'000LL;
    if (deadline_ns != UINT64_MAX) {
      const uint64_t now = umx::pal::MonotonicTimeNs();
      if (now >= deadline_ns) break;
      const uint64_t rem = deadline_ns - now;
      if (rem < static_cast<uint64_t>(wait_ns)) {
        wait_ns = static_cast<int64_t>(rem);
      }
    }

    umx::SampleMeta meta{};
    umx_err rc = sub.Take(buf.data(), static_cast<uint32_t>(buf.size()),
                          wait_ns, &meta, &g_stop);
    if (rc == UMX_ERR_NO_MEM && meta.payload_len > buf.size()) {
      buf.resize(meta.payload_len);
      rc = sub.TryTake(buf.data(), static_cast<uint32_t>(buf.size()), &meta);
    }
    if (rc == UMX_OK) {
      std::printf("[%s] seq=%u stamp_ns=%llu src=%u len=%u flags=0x%04x\n",
                  topic, meta.seq,
                  static_cast<unsigned long long>(meta.stamp_ns),
                  meta.source_id, meta.payload_len, meta.flags);
      if (ascii_mode) {
        PrintAsciiDump(buf.data(), meta.payload_len);
      } else {
        PrintHexDump(buf.data(), meta.payload_len);
      }
      std::fflush(stdout);
      ++printed;
    } else if (rc == UMX_ERR_CANCELED) {
      break;
    }
  }
  return 0;
}

int CmdClean(const umx::NodeOptions &nopts, int argc, char **argv) {
  bool dry_run = false;
  for (int i = 0; i < argc; ++i) {
    if (std::strcmp(argv[i], "--dry-run") == 0) {
      dry_run = true;
    }
  }

  umx::ShmOpenOptions sopts{};
  sopts.domain = nopts.domain;
  sopts.base_dir = nopts.shm_dir;

  char dir_path[umx::kMaxShmPathLength];
  const umx_err drc =
      umx::ShmRegion::ResolveDomainDir(sopts, dir_path, sizeof(dir_path));
  if (drc != UMX_OK) {
    std::fprintf(stderr, "error: invalid domain/shm-dir (%d)\n",
                 static_cast<int>(drc));
    return 1;
  }

  DIR *dir = ::opendir(dir_path);
  if (!dir) {
    if (errno == ENOENT) {
      std::printf("cleaned=0 active_skipped=0 (directory does not exist: %s)\n",
                  dir_path);
      return 0;
    }
    std::fprintf(stderr, "error: cannot open '%s': %s\n", dir_path,
                 std::strerror(errno));
    return 1;
  }

  uint32_t cleaned = 0u;
  uint32_t skipped = 0u;

  struct dirent *ent = nullptr;
  while ((ent = ::readdir(dir)) != nullptr) {
    const size_t nlen = std::strlen(ent->d_name);
    if (nlen < 5u || std::strcmp(ent->d_name + nlen - 4u, ".shm") != 0) {
      continue;
    }
    char full_path[umx::kMaxShmPathLength];
    const int wn =
        std::snprintf(full_path, sizeof(full_path), "%s/%s", dir_path,
                      ent->d_name);
    if (wn < 0 || static_cast<size_t>(wn) >= sizeof(full_path)) continue;

    const int fd = ::open(full_path, O_RDONLY);
    if (fd < 0) continue;

    // Non-blocking exclusive flock succeeds ONLY when zero live processes hold
    // a shared lock on this SHM backing file!
    if (::flock(fd, LOCK_EX | LOCK_NB) == 0) {
      if (dry_run) {
        std::printf("[dry-run] orphan: %s\n", full_path);
        ++cleaned;
      } else if (::unlink(full_path) == 0) {
        std::printf("removed orphan: %s\n", full_path);
        ++cleaned;
      }
      (void)::flock(fd, LOCK_UN);
    } else {
      ++skipped;
    }
    ::close(fd);
  }
  ::closedir(dir);

  std::printf("cleaned=%u active_skipped=%u\n", cleaned, skipped);
  return 0;
}

}  // namespace

int main(int argc, char **argv) {
  std::signal(SIGINT, &OnSignal);
  std::signal(SIGTERM, &OnSignal);

  umx::NodeOptions nopts{};
  int idx = 1;
  while (idx < argc) {
    if ((std::strcmp(argv[idx], "-d") == 0 ||
         std::strcmp(argv[idx], "--domain") == 0) &&
        idx + 1 < argc) {
      nopts.domain = argv[idx + 1];
      idx += 2;
    } else if (std::strcmp(argv[idx], "--shm-dir") == 0 && idx + 1 < argc) {
      nopts.shm_dir = argv[idx + 1];
      idx += 2;
    } else if (std::strcmp(argv[idx], "-h") == 0 ||
               std::strcmp(argv[idx], "--help") == 0) {
      PrintUsage();
      return 0;
    } else {
      break;
    }
  }

  if (idx >= argc) {
    PrintUsage();
    return 2;
  }

  const char *cmd = argv[idx++];
  const int sub_argc = argc - idx;
  char **sub_argv = argv + idx;

  if (std::strcmp(cmd, "clean") == 0) {
    return CmdClean(nopts, sub_argc, sub_argv);
  }

  umx::Node node(nopts);
  if (!node) {
    std::fprintf(stderr, "error: failed to initialize UMX Node (%d)\n",
                 static_cast<int>(node.error()));
    return 1;
  }

  if (std::strcmp(cmd, "list") == 0) {
    return CmdList(node, sub_argc, sub_argv);
  }
  if (std::strcmp(cmd, "info") == 0) {
    return CmdInfo(node, nopts, sub_argc, sub_argv);
  }
  if (std::strcmp(cmd, "hz") == 0) {
    return CmdHz(node, sub_argc, sub_argv);
  }
  if (std::strcmp(cmd, "echo") == 0) {
    return CmdEcho(node, sub_argc, sub_argv);
  }

  std::fprintf(stderr, "error: unknown command '%s'\n", cmd);
  PrintUsage();
  return 2;
}
