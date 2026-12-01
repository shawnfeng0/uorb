/**
 * @file region.h
 * Contiguous memory region abstractions for UMX channels:
 *   - RegionView:   non-owning (uint8_t*, size_t) slice passed to RingChannel
 *   - StaticRegion: caller-provided static buffer (MCU zero-heap mode)
 *   - HeapRegion:   128-byte aligned heap buffer via umx::pal::AllocAligned
 *   - ShmRegion:    lock-free-ready POSIX file-backed mmap region with
 *                   flock-serialized init, physical preallocation (anti-SIGBUS),
 *                   and lock-downgrade liveness tracking (Linux & macOS).
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <umx/types.h>
#include <umx_pal/pal.h>

namespace umx {

constexpr size_t kMaxTopicLength = 120;
constexpr size_t kMaxDomainLength = 48;
constexpr size_t kMaxShmPathLength = 256;

/// Validate a canonical UMX topic name:
///   - Must start with '/' and not end with '/'
///   - Length in [2, kMaxTopicLength]
///   - Allowed chars: [A-Za-z0-9_./@-] (no '~', spaces, or control chars)
///   - No empty segments ("//") or dot segments ("/." or "/..")
bool ValidateTopicName(const char *topic) noexcept;

/// Validate a domain identifier ([A-Za-z0-9_-], length in [1, kMaxDomainLength]).
bool ValidateDomainName(const char *domain) noexcept;

/// Reversible 1-to-1 encoding between topic path ("/sensor/imu/0") and flat
/// filename ("sensor~imu~0.shm") with zero collision and zero path traversal.
bool EncodeTopicFilename(const char *topic, char *out_buf, size_t out_cap) noexcept;
bool DecodeTopicFilename(const char *filename, char *out_topic, size_t out_cap) noexcept;

// ============================================================================
// RegionView (Uniform non-owning memory slice consumed by L2 Ring/Pool)
// ============================================================================

struct RegionView {
  uint8_t *data{nullptr};
  size_t size{0};

  bool valid() const noexcept { return data != nullptr && size > 0; }
  explicit operator bool() const noexcept { return valid(); }
};

// ============================================================================
// StaticRegion (Wraps caller-supplied static array — zero dynamic allocation)
// ============================================================================

class StaticRegion {
 public:
  StaticRegion() noexcept = default;

  /// Attach an external buffer; verifies `alignment` (power of two, default 64B).
  /// Optionally zero-initializes the buffer when `zero_init` is true.
  umx_err Attach(void *buffer, size_t size, size_t required_alignment = 64,
                 bool zero_init = true) noexcept;

  void Reset() noexcept {
    data_ = nullptr;
    size_ = 0;
  }

  uint8_t *data() const noexcept { return data_; }
  size_t size() const noexcept { return size_; }
  bool valid() const noexcept { return data_ != nullptr && size_ > 0; }
  RegionView view() const noexcept { return RegionView{data_, size_}; }

 private:
  uint8_t *data_{nullptr};
  size_t size_{0};
};

// ============================================================================
// HeapRegion (128-byte aligned intra-process buffer via umx::pal)
// ============================================================================

class HeapRegion {
 public:
  HeapRegion() noexcept = default;
  ~HeapRegion() noexcept { Close(); }

  HeapRegion(const HeapRegion &) = delete;
  HeapRegion &operator=(const HeapRegion &) = delete;

  HeapRegion(HeapRegion &&other) noexcept
      : data_(other.data_), size_(other.size_) {
    other.data_ = nullptr;
    other.size_ = 0;
  }

  HeapRegion &operator=(HeapRegion &&other) noexcept {
    if (this != &other) {
      Close();
      data_ = other.data_;
      size_ = other.size_;
      other.data_ = nullptr;
      other.size_ = 0;
    }
    return *this;
  }

  umx_err Allocate(size_t size,
                   size_t alignment = pal::kShmCacheLineSize) noexcept;
  void Close() noexcept;

  uint8_t *data() const noexcept { return data_; }
  size_t size() const noexcept { return size_; }
  bool valid() const noexcept { return data_ != nullptr && size_ > 0; }
  RegionView view() const noexcept { return RegionView{data_, size_}; }

 private:
  uint8_t *data_{nullptr};
  size_t size_{0};
};

// ============================================================================
// ShmRegion (Cross-process POSIX mmap segment; compiled when UMX_ENABLE_SHM=ON)
// ============================================================================

struct ShmOpenOptions {
  /// Optional override directory; if nullptr, uses $UMX_SHM_DIR or platform
  /// default ("/dev/shm/umx" on Linux, "/tmp/umx" on macOS).
  const char *base_dir{nullptr};
  /// Optional domain name; if nullptr, uses $UMX_DOMAIN or "default".
  const char *domain{nullptr};
  /// POSIX file mode for newly created SHM files (default 0600 same-user safe).
  uint32_t file_mode{0600};
  /// If true and an existing segment has 0 live holders (`was_abandoned`) with
  /// a mismatched file size, recreate it cleanly to `size`.
  bool recreate_if_abandoned_size_mismatch{true};
};

/// Callback invoked under exclusive `LOCK_EX` when creating a fresh segment
/// (`was_abandoned == false`) or taking over an abandoned segment whose all
/// previous holders exited/crashed (`was_abandoned == true`).
/// Return UMX_OK on success; returning an error aborts OpenOrCreate.
using ShmInitFn = umx_err (*)(void *addr, size_t size, bool was_abandoned,
                              void *ctx);

/// Callback invoked under shared `LOCK_SH` when attaching to an active segment
/// that currently has at least one live peer holding `LOCK_SH`.
using ShmVerifyFn = umx_err (*)(const void *addr, size_t size, void *ctx);

struct ShmOpenOutcome {
  bool created{false};       /**< True if a brand-new backing file was initialized */
  bool was_abandoned{false}; /**< True if an existing file had zero live holders */
};

class ShmRegion {
 public:
  ShmRegion() noexcept = default;
  ~ShmRegion() noexcept { Close(); }

  ShmRegion(const ShmRegion &) = delete;
  ShmRegion &operator=(const ShmRegion &) = delete;

  ShmRegion(ShmRegion &&other) noexcept;
  ShmRegion &operator=(ShmRegion &&other) noexcept;

  /// Build full domain directory path `<base_dir>/<domain>`.
  static umx_err ResolveDomainDir(const ShmOpenOptions &opts, char *out_dir,
                                  size_t out_cap) noexcept;

  /// Build full filesystem path `<base_dir>/<domain>/<encoded_topic>.shm`.
  static umx_err ResolveTopicPath(const char *topic, const ShmOpenOptions &opts,
                                  char *out_path, size_t out_cap) noexcept;

  /// Race-free open-or-create with physical page preallocation (anti-SIGBUS)
  /// and automatic `LOCK_EX` -> `LOCK_SH` downgrade for daemonless liveness.
  umx_err OpenOrCreate(const char *topic, size_t size,
                       const ShmOpenOptions &opts, ShmInitFn init_fn,
                       ShmVerifyFn verify_fn, void *cb_ctx,
                       ShmOpenOutcome *outcome = nullptr) noexcept;

  /// Open an already-existing SHM segment without knowing its size upfront.
  /// Returns UMX_ERR_NOT_FOUND if the segment does not exist.
  umx_err OpenExisting(const char *topic, const ShmOpenOptions &opts,
                       ShmVerifyFn verify_fn = nullptr, void *cb_ctx = nullptr,
                       bool read_only = false) noexcept;

  /// Unmap memory and close fd (releases this endpoint's `LOCK_SH`).
  /// Does NOT unlink the backing file so peers and late joiners remain valid.
  void Close() noexcept;

  /// Explicitly unlink the backing file for a topic in a domain (cleanup helper).
  static umx_err UnlinkTopic(const char *topic,
                             const ShmOpenOptions &opts) noexcept;

  uint8_t *data() const noexcept { return data_; }
  size_t size() const noexcept { return size_; }
  int fd() const noexcept { return fd_; }
  const char *path() const noexcept { return path_; }
  bool valid() const noexcept { return data_ != nullptr && size_ > 0 && fd_ >= 0; }
  RegionView view() const noexcept { return RegionView{data_, size_}; }

 private:
  uint8_t *data_{nullptr};
  size_t size_{0};
  int fd_{-1};
  char path_[kMaxShmPathLength]{};
};

}  // namespace umx
