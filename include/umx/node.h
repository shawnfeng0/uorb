/**
 * @file node.h
 * L3 Communication Facade: Node, Publisher<T>, Subscriber<T>, Loan<T>,
 * BytesPublisher, BytesSubscriber, RawPublisher, RawSubscriber, and Topic discovery.
 *
 * Strictly C++14 with -fno-exceptions -fno-rtti and zero STL container usage.
 * All handles expose `explicit operator bool()` and `error()`.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <atomic>
#include <type_traits>

#include <umx/frame_pool.h>
#include <umx/inline_ring.h>
#include <umx/region.h>
#include <umx/topic.h>
#include <umx/types.h>
#include <umx/wake.h>
#include <umx/zero_copy_ring.h>

namespace umx {

namespace detail {
struct ChannelBacking;
void RetainBacking(ChannelBacking *b) noexcept;
void ReleaseBacking(ChannelBacking *b) noexcept;
InlineRing BackingInlineRing(ChannelBacking *b) noexcept;
ZeroCopyRing BackingZeroCopyRing(ChannelBacking *b) noexcept;
FramePool BackingFramePool(ChannelBacking *b) noexcept;
ChannelMode BackingMode(const ChannelBacking *b) noexcept;
const ChannelContractHeader *BackingContract(const ChannelBacking *b) noexcept;
}  // namespace detail

struct NodeOptions {
  const char *domain{nullptr};   // nullptr => $UMX_DOMAIN or "default"
  const char *shm_dir{nullptr};  // nullptr => $UMX_SHM_DIR or platform default
  uint32_t source_id{0u};        // Default source_id stamped on published samples
  uint32_t shm_file_mode{0600u};
};

struct TopicInfo {
  char topic[kMaxTopicLength + 1u]{};
  ChannelMode mode{ChannelMode::kInline};
  Scope scope{Scope::kMachine};
  Encoding encoding{Encoding::kRawPod};
  OverflowPolicy overflow{OverflowPolicy::kOverwriteOldest};
  Durability durability{Durability::kTransientLocal};
  RetentionPolicy retention{RetentionPolicy::kDefault};
  uint32_t type_hash{0u};
  uint32_t payload_size{0u};
  uint32_t queue_depth{0u};
  uint32_t active_pubs{0u};
  uint32_t active_subs{0u};
  bool is_shm{false};
};

using TopicListCallback = bool (*)(const TopicInfo *info, void *ctx);

struct RawChannelConfig {
  ChannelMode mode{ChannelMode::kInline};
  uint32_t type_hash{0u};
  uint32_t payload_size{0u};   // Fixed size for kInline; optional max for kZeroCopy
  uint32_t payload_align{8u};
  uint32_t queue_depth{8u};
  size_t arena_bytes{65536u};  // Used when mode == ChannelMode::kZeroCopy
  uint32_t max_subscribers{8u};
  OverflowPolicy overflow{OverflowPolicy::kOverwriteOldest};
  Durability durability{Durability::kTransientLocal};
  Scope scope{Scope::kMachine};
  Encoding encoding{Encoding::kRawBytes};
  RetentionPolicy retention{RetentionPolicy::kDefault};
};

// ============================================================================
// Typed Loan<T>, Publisher<T>, Subscriber<T> (Fixed-Size InlineRing)
// ============================================================================

template <typename T>
class Loan {
 public:
  Loan() noexcept = default;
  explicit Loan(umx_err err) noexcept : err_(err) {}
  ~Loan() noexcept { Discard(); }

  Loan(const Loan &) = delete;
  Loan &operator=(const Loan &) = delete;

  Loan(Loan &&other) noexcept
      : backing_(other.backing_), loan_(static_cast<InlineLoan &&>(other.loan_)),
        err_(other.err_) {
    other.backing_ = nullptr;
    other.err_ = UMX_ERR_INVALID;
  }

  Loan &operator=(Loan &&other) noexcept {
    if (this != &other) {
      Discard();
      backing_ = other.backing_;
      loan_ = static_cast<InlineLoan &&>(other.loan_);
      err_ = other.err_;
      other.backing_ = nullptr;
      other.err_ = UMX_ERR_INVALID;
    }
    return *this;
  }

  bool valid() const noexcept { return err_ == UMX_OK && loan_.valid(); }
  explicit operator bool() const noexcept { return valid(); }
  umx_err error() const noexcept { return err_; }

  T *get() noexcept { return static_cast<T *>(loan_.data()); }
  const T *get() const noexcept { return static_cast<const T *>(loan_.data()); }
  T *operator->() noexcept { return get(); }
  const T *operator->() const noexcept { return get(); }
  T &operator*() noexcept { return *get(); }
  const T &operator*() const noexcept { return *get(); }

  umx_err Send(uint64_t stamp_ns = 0u, uint16_t flags = 0u) noexcept {
    if (!valid()) {
      return err_ != UMX_OK ? err_ : UMX_ERR_INVALID;
    }
    const umx_err rc = loan_.Send(stamp_ns, flags);
    detail::ReleaseBacking(backing_);
    backing_ = nullptr;
    err_ = UMX_ERR_INVALID;
    return rc;
  }

  void Discard() noexcept {
    loan_.Discard();
    if (backing_) {
      detail::ReleaseBacking(backing_);
      backing_ = nullptr;
    }
  }

 private:
  template <typename U>
  friend class Publisher;

  Loan(detail::ChannelBacking *b, InlineLoan &&l) noexcept
      : backing_(b), loan_(static_cast<InlineLoan &&>(l)), err_(UMX_OK) {
    detail::RetainBacking(backing_);
  }

  detail::ChannelBacking *backing_{nullptr};
  InlineLoan loan_{};
  umx_err err_{UMX_ERR_INVALID};
};

template <typename T>
class Publisher {
 public:
  static_assert(
      IsWireSafePod<T>::value,
      "umx::Publisher<T> requires wire-safe POD struct T without pointers or "
      "function pointers (use EncodedPublisher<T> or LocalChannel<T>)");

  Publisher() noexcept = default;
  explicit Publisher(umx_err err) noexcept : err_(err) {}
  ~Publisher() noexcept { Close(); }

  Publisher(const Publisher &) = delete;
  Publisher &operator=(const Publisher &) = delete;

  Publisher(Publisher &&other) noexcept
      : backing_(other.backing_),
        writer_(static_cast<InlineWriter &&>(other.writer_)),
        err_(other.err_) {
    other.backing_ = nullptr;
    other.err_ = UMX_ERR_INVALID;
  }

  Publisher &operator=(Publisher &&other) noexcept {
    if (this != &other) {
      Close();
      backing_ = other.backing_;
      writer_ = static_cast<InlineWriter &&>(other.writer_);
      err_ = other.err_;
      other.backing_ = nullptr;
      other.err_ = UMX_ERR_INVALID;
    }
    return *this;
  }

  bool valid() const noexcept { return err_ == UMX_OK && writer_.valid(); }
  explicit operator bool() const noexcept { return valid(); }
  umx_err error() const noexcept { return err_; }

  void Close() noexcept {
    writer_.Close();
    if (backing_) {
      detail::ReleaseBacking(backing_);
      backing_ = nullptr;
    }
  }

  umx_err Publish(const T &msg, uint64_t stamp_ns = 0u,
                  uint16_t flags = 0u) noexcept {
    if (!valid()) return err_ != UMX_OK ? err_ : UMX_ERR_INVALID;
    return writer_.Publish(&msg, stamp_ns, flags);
  }

  Loan<T> LoanSample() noexcept {
    if (!valid()) {
      return Loan<T>(err_ != UMX_OK ? err_ : UMX_ERR_INVALID);
    }
    InlineLoan raw_loan;
    const umx_err rc = writer_.Loan(&raw_loan);
    if (rc != UMX_OK) {
      return Loan<T>(rc);
    }
    return Loan<T>(backing_, static_cast<InlineLoan &&>(raw_loan));
  }

  uint32_t SubscriberCount() const noexcept {
    return valid() ? writer_.SubscriberCount() : 0u;
  }

 private:
  friend class Node;

  Publisher(detail::ChannelBacking *b, InlineWriter &&w) noexcept
      : backing_(b), writer_(static_cast<InlineWriter &&>(w)), err_(UMX_OK) {}

  detail::ChannelBacking *backing_{nullptr};
  InlineWriter writer_{};
  umx_err err_{UMX_ERR_INVALID};
};

template <typename T>
class Subscriber {
 public:
  static_assert(
      IsWireSafePod<T>::value,
      "umx::Subscriber<T> requires wire-safe POD struct T without pointers or "
      "function pointers (use EncodedSubscriber<T> or LocalChannel<T>)");

  Subscriber() noexcept = default;
  explicit Subscriber(umx_err err) noexcept : err_(err) {}
  ~Subscriber() noexcept { Close(); }

  Subscriber(const Subscriber &) = delete;
  Subscriber &operator=(const Subscriber &) = delete;

  Subscriber(Subscriber &&other) noexcept
      : backing_(other.backing_),
        reader_(static_cast<InlineReader &&>(other.reader_)),
        max_age_ns_(other.max_age_ns_),
        expired_count_(other.expired_count_),
        err_(other.err_) {
    other.backing_ = nullptr;
    other.max_age_ns_ = 0u;
    other.expired_count_ = 0u;
    other.err_ = UMX_ERR_INVALID;
  }

  Subscriber &operator=(Subscriber &&other) noexcept {
    if (this != &other) {
      Close();
      backing_ = other.backing_;
      reader_ = static_cast<InlineReader &&>(other.reader_);
      max_age_ns_ = other.max_age_ns_;
      expired_count_ = other.expired_count_;
      err_ = other.err_;
      other.backing_ = nullptr;
      other.max_age_ns_ = 0u;
      other.expired_count_ = 0u;
      other.err_ = UMX_ERR_INVALID;
    }
    return *this;
  }

  bool valid() const noexcept { return err_ == UMX_OK && reader_.valid(); }
  explicit operator bool() const noexcept { return valid(); }
  umx_err error() const noexcept { return err_; }

  void Close() noexcept {
    reader_.Close();
    if (backing_) {
      detail::ReleaseBacking(backing_);
      backing_ = nullptr;
    }
  }

  /// Configure optional message lifespan (max age from SampleMeta::published_ns).
  /// 0 disables lifespan filtering (default). Stale samples are skipped and counted
  /// in `expired_count()`.
  void SetMaxAgeNs(uint64_t max_age_ns) noexcept { max_age_ns_ = max_age_ns; }
  uint64_t max_age_ns() const noexcept { return max_age_ns_; }
  uint64_t expired_count() const noexcept { return expired_count_; }

  bool HasData() const noexcept { return valid() && reader_.HasData(); }

  umx_err WaitForData(int64_t timeout_ns,
                      const std::atomic<bool> *cancel = nullptr) const noexcept {
    if (!valid()) return err_ != UMX_OK ? err_ : UMX_ERR_INVALID;
    return reader_.WaitForData(timeout_ns, cancel);
  }

  umx_err TryTake(T *out, SampleMeta *meta_out = nullptr) noexcept {
    if (!valid() || !out) return UMX_ERR_INVALID;
    for (;;) {
      SampleMeta m{};
      const umx_err rc = reader_.TryTake(out, &m);
      if (rc != UMX_OK) return rc;
      if (max_age_ns_ > 0u) {
        const uint64_t now = pal::MonotonicTimeNs();
        if (now > m.published_ns && (now - m.published_ns) > max_age_ns_) {
          ++expired_count_;
          continue;
        }
      }
      if (meta_out) {
        *meta_out = m;
      }
      return UMX_OK;
    }
  }

  umx_err Take(T *out, int64_t timeout_ns = -1, SampleMeta *meta_out = nullptr,
               const std::atomic<bool> *cancel = nullptr) noexcept {
    if (!valid() || !out) return UMX_ERR_INVALID;
    const bool infinite = (timeout_ns < 0);
    const uint64_t deadline =
        (timeout_ns > 0)
            ? (pal::MonotonicTimeNs() + static_cast<uint64_t>(timeout_ns))
            : 0u;
    for (;;) {
      const umx_err rc = TryTake(out, meta_out);
      if (rc != UMX_ERR_EMPTY) {
        return rc;
      }
      if (timeout_ns == 0) {
        return UMX_ERR_TIMEOUT;
      }
      int64_t rem = -1;
      if (!infinite) {
        const uint64_t now = pal::MonotonicTimeNs();
        if (now >= deadline) {
          return UMX_ERR_TIMEOUT;
        }
        rem = static_cast<int64_t>(deadline - now);
      }
      const umx_err wrc = reader_.WaitForData(rem, cancel);
      if (wrc != UMX_OK) {
        return wrc;
      }
    }
  }

  uint64_t dropped_count() const noexcept {
    return valid() ? reader_.dropped_count() : 0u;
  }
  uint32_t group_id() const noexcept { return valid() ? reader_.group_id() : 0u; }
  bool is_strict() const noexcept { return valid() && reader_.is_strict(); }

  WaitChannelItem MakeWaitItem() const noexcept {
    return valid() ? reader_.MakeWaitItem() : WaitChannelItem{};
  }

 private:
  friend class Node;

  Subscriber(detail::ChannelBacking *b, InlineReader &&r) noexcept
      : backing_(b), reader_(static_cast<InlineReader &&>(r)), err_(UMX_OK) {}

  detail::ChannelBacking *backing_{nullptr};
  InlineReader reader_{};
  uint64_t max_age_ns_{0u};
  uint64_t expired_count_{0u};
  umx_err err_{UMX_ERR_INVALID};
};

// ============================================================================
// Variable-Length Zero-Copy BytesLoan, BytesView, BytesPublisher, BytesSubscriber
// ============================================================================

class BytesLoan {
 public:
  BytesLoan() noexcept = default;
  explicit BytesLoan(umx_err err) noexcept : err_(err) {}
  ~BytesLoan() noexcept { Discard(); }

  BytesLoan(const BytesLoan &) = delete;
  BytesLoan &operator=(const BytesLoan &) = delete;

  BytesLoan(BytesLoan &&other) noexcept;
  BytesLoan &operator=(BytesLoan &&other) noexcept;

  bool valid() const noexcept { return err_ == UMX_OK && loan_.valid(); }
  explicit operator bool() const noexcept { return valid(); }
  umx_err error() const noexcept { return err_; }

  void *data() noexcept { return loan_.data(); }
  const void *data() const noexcept { return loan_.data(); }
  uint8_t *bytes() noexcept { return loan_.bytes(); }
  uint32_t capacity() const noexcept { return loan_.capacity(); }
  uint32_t seq() const noexcept { return loan_.seq(); }

  umx_err Send(uint32_t actual_len, uint64_t stamp_ns = 0u,
               uint16_t flags = 0u) noexcept;
  void Discard() noexcept;

 private:
  friend class BytesPublisher;

  BytesLoan(detail::ChannelBacking *b, ZeroCopyLoan &&l) noexcept;

  detail::ChannelBacking *backing_{nullptr};
  ZeroCopyLoan loan_{};
  umx_err err_{UMX_ERR_INVALID};
};

class BytesView {
 public:
  BytesView() noexcept = default;
  ~BytesView() noexcept { Release(); }

  BytesView(const BytesView &) = delete;
  BytesView &operator=(const BytesView &) = delete;

  BytesView(BytesView &&other) noexcept;
  BytesView &operator=(BytesView &&other) noexcept;

  bool valid() const noexcept { return view_.valid(); }
  explicit operator bool() const noexcept { return valid(); }

  const void *data() const noexcept { return view_.data(); }
  const uint8_t *bytes() const noexcept { return view_.bytes(); }
  uint32_t size() const noexcept { return view_.size(); }
  const SampleMeta &meta() const noexcept { return view_.meta(); }

  void Release() noexcept;

 private:
  friend class BytesSubscriber;
  friend class RawSubscriber;

  BytesView(detail::ChannelBacking *b, SampleView &&v) noexcept;

  detail::ChannelBacking *backing_{nullptr};
  SampleView view_{};
};

class BytesPublisher {
 public:
  BytesPublisher() noexcept = default;
  explicit BytesPublisher(umx_err err) noexcept : err_(err) {}
  ~BytesPublisher() noexcept { Close(); }

  BytesPublisher(const BytesPublisher &) = delete;
  BytesPublisher &operator=(const BytesPublisher &) = delete;

  BytesPublisher(BytesPublisher &&other) noexcept;
  BytesPublisher &operator=(BytesPublisher &&other) noexcept;

  bool valid() const noexcept { return err_ == UMX_OK && writer_.valid(); }
  explicit operator bool() const noexcept { return valid(); }
  umx_err error() const noexcept { return err_; }

  void Close() noexcept;

  BytesLoan LoanBytes(uint32_t size) noexcept;
  umx_err Publish(const void *data, uint32_t size, uint64_t stamp_ns = 0u,
                  uint16_t flags = 0u) noexcept;

  /// Zero-extra-copy in-place Codec<T> encode directly into the circular ByteArena
  /// with automatic Shrink-on-Send returning unused upper-bound bytes.
  template <typename T>
  umx_err PublishEncoded(const T &msg, uint64_t stamp_ns = 0u,
                         uint16_t flags = 0u) noexcept {
    if (!valid()) return err_ != UMX_OK ? err_ : UMX_ERR_INVALID;
    const size_t max_sz = Codec<T>::MaxEncodedSize(msg);
    if (max_sz > UINT32_MAX) return UMX_ERR_INVALID;
    BytesLoan loan = LoanBytes(static_cast<uint32_t>(max_sz));
    if (!loan) return loan.error();
    uint32_t actual_len = 0u;
    if (!Codec<T>::Encode(msg, loan.data(), loan.capacity(), &actual_len) ||
        actual_len > loan.capacity()) {
      loan.Discard();
      return UMX_ERR_INVALID;
    }
    return loan.Send(actual_len, stamp_ns, flags);
  }

  uint32_t SubscriberCount() const noexcept {
    return valid() ? writer_.SubscriberCount() : 0u;
  }

 private:
  friend class Node;

  BytesPublisher(detail::ChannelBacking *b, ZeroCopyWriter &&w) noexcept;

  detail::ChannelBacking *backing_{nullptr};
  ZeroCopyWriter writer_{};
  umx_err err_{UMX_ERR_INVALID};
};

class BytesSubscriber {
 public:
  BytesSubscriber() noexcept = default;
  explicit BytesSubscriber(umx_err err) noexcept : err_(err) {}
  ~BytesSubscriber() noexcept { Close(); }

  BytesSubscriber(const BytesSubscriber &) = delete;
  BytesSubscriber &operator=(const BytesSubscriber &) = delete;

  BytesSubscriber(BytesSubscriber &&other) noexcept;
  BytesSubscriber &operator=(BytesSubscriber &&other) noexcept;

  bool valid() const noexcept { return err_ == UMX_OK && reader_.valid(); }
  explicit operator bool() const noexcept { return valid(); }
  umx_err error() const noexcept { return err_; }

  void Close() noexcept;

  /// Configure optional message lifespan (max age from SampleMeta::published_ns).
  /// 0 disables lifespan filtering (default).
  void SetMaxAgeNs(uint64_t max_age_ns) noexcept { max_age_ns_ = max_age_ns; }
  uint64_t max_age_ns() const noexcept { return max_age_ns_; }
  uint64_t expired_count() const noexcept { return expired_count_; }

  bool HasData() const noexcept { return valid() && reader_.HasData(); }
  umx_err WaitForData(int64_t timeout_ns,
                      const std::atomic<bool> *cancel = nullptr) const noexcept;
  umx_err TryTakeView(BytesView *out_view) noexcept;
  umx_err TakeView(BytesView *out_view, int64_t timeout_ns = -1,
                   const std::atomic<bool> *cancel = nullptr) noexcept;

  template <typename T>
  umx_err TryTakeDecoded(T *out_msg, SampleMeta *meta_out = nullptr) noexcept {
    if (!out_msg) return UMX_ERR_INVALID;
    BytesView view;
    const umx_err rc = TryTakeView(&view);
    if (rc != UMX_OK) return rc;
    if (!Codec<T>::Decode(view.data(), view.size(), out_msg)) {
      return UMX_ERR_CORRUPTED;
    }
    if (meta_out) {
      *meta_out = view.meta();
    }
    return UMX_OK;
  }

  uint64_t dropped_count() const noexcept {
    return valid() ? reader_.dropped_count() : 0u;
  }
  uint32_t group_id() const noexcept { return valid() ? reader_.group_id() : 0u; }
  bool is_strict() const noexcept { return valid() && reader_.is_strict(); }

  WaitChannelItem MakeWaitItem() const noexcept {
    return valid() ? reader_.MakeWaitItem() : WaitChannelItem{};
  }

 private:
  friend class Node;

  BytesSubscriber(detail::ChannelBacking *b, ZeroCopyReader &&r) noexcept;

  detail::ChannelBacking *backing_{nullptr};
  ZeroCopyReader reader_{};
  uint64_t max_age_ns_{0u};
  uint64_t expired_count_{0u};
  umx_err err_{UMX_ERR_INVALID};
};

// ============================================================================
// Fixed-Size Large-Frame Zero-Copy FrameLoan, FrameView, FramePublisher/Sub
// ============================================================================

class FrameLoan {
 public:
  FrameLoan() noexcept = default;
  explicit FrameLoan(umx_err err) noexcept : err_(err) {}
  ~FrameLoan() noexcept { Discard(); }

  FrameLoan(const FrameLoan &) = delete;
  FrameLoan &operator=(const FrameLoan &) = delete;

  FrameLoan(FrameLoan &&other) noexcept;
  FrameLoan &operator=(FrameLoan &&other) noexcept;

  bool valid() const noexcept { return err_ == UMX_OK && loan_.valid(); }
  explicit operator bool() const noexcept { return valid(); }
  umx_err error() const noexcept { return err_; }

  void *data() noexcept { return loan_.data(); }
  const void *data() const noexcept { return loan_.data(); }
  uint8_t *bytes() noexcept { return loan_.bytes(); }
  uint32_t capacity() const noexcept { return loan_.capacity(); }
  uint32_t slot_index() const noexcept { return loan_.slot_index(); }

  umx_err Send(uint32_t actual_len, uint64_t stamp_ns = 0u,
               uint16_t flags = 0u) noexcept;
  umx_err SendFull(uint64_t stamp_ns = 0u, uint16_t flags = 0u) noexcept {
    return Send(capacity(), stamp_ns, flags);
  }
  void Discard() noexcept;

 private:
  friend class FramePublisher;

  FrameLoan(detail::ChannelBacking *b, FramePoolLoan &&l) noexcept;

  detail::ChannelBacking *backing_{nullptr};
  FramePoolLoan loan_{};
  umx_err err_{UMX_ERR_INVALID};
};

class FrameView {
 public:
  FrameView() noexcept = default;
  ~FrameView() noexcept { Release(); }

  FrameView(const FrameView &) = delete;
  FrameView &operator=(const FrameView &) = delete;

  FrameView(FrameView &&other) noexcept;
  FrameView &operator=(FrameView &&other) noexcept;

  bool valid() const noexcept { return view_.valid(); }
  explicit operator bool() const noexcept { return valid(); }

  const void *data() const noexcept { return view_.data(); }
  const uint8_t *bytes() const noexcept { return view_.bytes(); }
  uint32_t size() const noexcept { return view_.size(); }
  uint32_t slot_index() const noexcept { return view_.slot_index(); }
  const SampleMeta &meta() const noexcept { return view_.meta(); }

  void Release() noexcept;

 private:
  friend class FrameSubscriber;

  FrameView(detail::ChannelBacking *b, FramePoolView &&v) noexcept;

  detail::ChannelBacking *backing_{nullptr};
  FramePoolView view_{};
};

class FramePublisher {
 public:
  FramePublisher() noexcept = default;
  explicit FramePublisher(umx_err err) noexcept : err_(err) {}
  ~FramePublisher() noexcept { Close(); }

  FramePublisher(const FramePublisher &) = delete;
  FramePublisher &operator=(const FramePublisher &) = delete;

  FramePublisher(FramePublisher &&other) noexcept;
  FramePublisher &operator=(FramePublisher &&other) noexcept;

  bool valid() const noexcept { return err_ == UMX_OK && writer_.valid(); }
  explicit operator bool() const noexcept { return valid(); }
  umx_err error() const noexcept { return err_; }

  void Close() noexcept;

  FrameLoan LoanFrame() noexcept;
  umx_err Publish(const void *data, uint32_t len, uint64_t stamp_ns = 0u,
                  uint16_t flags = 0u) noexcept;
  uint32_t SubscriberCount() const noexcept {
    return valid() ? writer_.SubscriberCount() : 0u;
  }

 private:
  friend class Node;

  FramePublisher(detail::ChannelBacking *b, FramePoolWriter &&w) noexcept;

  detail::ChannelBacking *backing_{nullptr};
  FramePoolWriter writer_{};
  umx_err err_{UMX_ERR_INVALID};
};

class FrameSubscriber {
 public:
  FrameSubscriber() noexcept = default;
  explicit FrameSubscriber(umx_err err) noexcept : err_(err) {}
  ~FrameSubscriber() noexcept { Close(); }

  FrameSubscriber(const FrameSubscriber &) = delete;
  FrameSubscriber &operator=(const FrameSubscriber &) = delete;

  FrameSubscriber(FrameSubscriber &&other) noexcept;
  FrameSubscriber &operator=(FrameSubscriber &&other) noexcept;

  bool valid() const noexcept { return err_ == UMX_OK && reader_.valid(); }
  explicit operator bool() const noexcept { return valid(); }
  umx_err error() const noexcept { return err_; }

  void Close() noexcept;

  void SetMaxAgeNs(uint64_t max_age_ns) noexcept { max_age_ns_ = max_age_ns; }
  uint64_t max_age_ns() const noexcept { return max_age_ns_; }
  uint64_t expired_count() const noexcept { return expired_count_; }

  bool HasData() const noexcept { return valid() && reader_.HasData(); }
  umx_err WaitForData(int64_t timeout_ns,
                      const std::atomic<bool> *cancel = nullptr) const noexcept;
  umx_err TryTakeView(FrameView *out_view) noexcept;
  umx_err TakeView(FrameView *out_view, int64_t timeout_ns = -1,
                   const std::atomic<bool> *cancel = nullptr) noexcept;

  uint64_t dropped_count() const noexcept {
    return valid() ? reader_.dropped_count() : 0u;
  }

  WaitChannelItem MakeWaitItem() const noexcept {
    return valid() ? reader_.MakeWaitItem() : WaitChannelItem{};
  }

 private:
  friend class Node;

  FrameSubscriber(detail::ChannelBacking *b, FramePoolReader &&r) noexcept;

  detail::ChannelBacking *backing_{nullptr};
  FramePoolReader reader_{};
  uint64_t max_age_ns_{0u};
  uint64_t expired_count_{0u};
  umx_err err_{UMX_ERR_INVALID};
};

// ============================================================================
// Type-Erased RawPublisher / RawSubscriber (For Bridges, Recorders, & CLI)
// ============================================================================

class RawPublisher {
 public:
  RawPublisher() noexcept = default;
  explicit RawPublisher(umx_err err) noexcept : err_(err) {}
  ~RawPublisher() noexcept { Close(); }

  RawPublisher(const RawPublisher &) = delete;
  RawPublisher &operator=(const RawPublisher &) = delete;

  RawPublisher(RawPublisher &&other) noexcept;
  RawPublisher &operator=(RawPublisher &&other) noexcept;

  bool valid() const noexcept { return err_ == UMX_OK && backing_ != nullptr; }
  explicit operator bool() const noexcept { return valid(); }
  umx_err error() const noexcept { return err_; }

  void Close() noexcept;

  ChannelMode mode() const noexcept;
  const ChannelContractHeader *contract() const noexcept;
  umx_err Publish(const void *data, uint32_t len, uint64_t stamp_ns = 0u,
                  uint16_t flags = 0u) noexcept;
  uint32_t SubscriberCount() const noexcept;

 private:
  friend class Node;

  RawPublisher(detail::ChannelBacking *b, InlineWriter &&iw) noexcept;
  RawPublisher(detail::ChannelBacking *b, ZeroCopyWriter &&zw) noexcept;

  detail::ChannelBacking *backing_{nullptr};
  ChannelMode mode_{ChannelMode::kInline};
  InlineWriter inline_writer_{};
  ZeroCopyWriter zc_writer_{};
  umx_err err_{UMX_ERR_INVALID};
};

class RawSubscriber {
 public:
  RawSubscriber() noexcept = default;
  explicit RawSubscriber(umx_err err) noexcept : err_(err) {}
  ~RawSubscriber() noexcept { Close(); }

  RawSubscriber(const RawSubscriber &) = delete;
  RawSubscriber &operator=(const RawSubscriber &) = delete;

  RawSubscriber(RawSubscriber &&other) noexcept;
  RawSubscriber &operator=(RawSubscriber &&other) noexcept;

  bool valid() const noexcept { return err_ == UMX_OK && backing_ != nullptr; }
  explicit operator bool() const noexcept { return valid(); }
  umx_err error() const noexcept { return err_; }

  void Close() noexcept;

  /// Configure optional message lifespan (max age from SampleMeta::published_ns).
  /// 0 disables lifespan filtering (default).
  void SetMaxAgeNs(uint64_t max_age_ns) noexcept { max_age_ns_ = max_age_ns; }
  uint64_t max_age_ns() const noexcept { return max_age_ns_; }
  uint64_t expired_count() const noexcept { return expired_count_; }

  ChannelMode mode() const noexcept;
  const ChannelContractHeader *contract() const noexcept;
  TopicInfo Info() const noexcept;

  bool HasData() const noexcept;
  umx_err WaitForData(int64_t timeout_ns,
                      const std::atomic<bool> *cancel = nullptr) const noexcept;

  /// Copy the next sample's raw bytes into `dst` (up to `max_len`).
  /// Works identically regardless of whether the topic is InlineRing or ZeroCopyRing!
  /// If `max_len` is too small, fills `meta_out->payload_len` and returns UMX_ERR_NO_MEM.
  /// (On ZeroCopyRing, prefer `TryTakeView` for zero-copy reading or allocate >= Info().payload_size.)
  umx_err TryTake(void *dst, uint32_t max_len,
                  SampleMeta *meta_out = nullptr) noexcept;
  umx_err Take(void *dst, uint32_t max_len, int64_t timeout_ns = -1,
               SampleMeta *meta_out = nullptr,
               const std::atomic<bool> *cancel = nullptr) noexcept;

  /// Zero-copy view take when `mode() == ChannelMode::kZeroCopy`; returns
  /// UMX_ERR_UNSUPPORTED on InlineRing topics.
  umx_err TryTakeView(BytesView *out_view) noexcept;

  uint64_t dropped_count() const noexcept;
  WaitChannelItem MakeWaitItem() const noexcept;

 private:
  friend class Node;

  RawSubscriber(detail::ChannelBacking *b, InlineReader &&ir) noexcept;
  RawSubscriber(detail::ChannelBacking *b, ZeroCopyReader &&zr) noexcept;

  detail::ChannelBacking *backing_{nullptr};
  ChannelMode mode_{ChannelMode::kInline};
  InlineReader inline_reader_{};
  ZeroCopyReader zc_reader_{};
  uint64_t max_age_ns_{0u};
  uint64_t expired_count_{0u};
  umx_err err_{UMX_ERR_INVALID};
};

// ============================================================================
// Node (Domain Manager, Topic Discovery & Endpoint Factory)
// ============================================================================

class Node {
 public:
  explicit Node(const NodeOptions &opts = NodeOptions{}) noexcept;
  ~Node() noexcept;

  Node(const Node &) = delete;
  Node &operator=(const Node &) = delete;

  Node(Node &&other) noexcept;
  Node &operator=(Node &&other) noexcept;

  bool valid() const noexcept { return err_ == UMX_OK; }
  explicit operator bool() const noexcept { return valid(); }
  umx_err error() const noexcept { return err_; }

  const char *domain() const noexcept { return domain_; }
  uint32_t source_id() const noexcept { return source_id_; }

  // ---- Typed Fixed-Size Pub/Sub (InlineRing) ----

  template <typename T>
  Publisher<T> Advertise(const Topic<T> &topic) noexcept {
    return AdvertiseTypedImpl<T>(topic.path, topic.qos, topic.type_hash);
  }

  template <typename T>
  Publisher<T> Advertise(const BoundTopic<T> &topic) noexcept {
    if (!topic.path.valid()) return Publisher<T>(UMX_ERR_INVALID);
    return AdvertiseTypedImpl<T>(topic.c_str(), topic.qos, topic.type_hash);
  }

  template <typename T>
  Publisher<T> Advertise(const char *path,
                         TopicQos qos = TopicQos{}) noexcept {
    return AdvertiseTypedImpl<T>(path, qos, TypeHash<T>());
  }

  template <typename T>
  Subscriber<T> Subscribe(
      const Topic<T> &topic,
      ConsumePolicy policy = ConsumePolicy::kSequential) noexcept {
    SubscribeOptions opts{};
    opts.consume = policy;
    return SubscribeTypedImpl<T>(topic.path, topic.qos, topic.type_hash, opts);
  }

  template <typename T>
  Subscriber<T> Subscribe(const Topic<T> &topic,
                          const SubscribeOptions &opts) noexcept {
    return SubscribeTypedImpl<T>(topic.path, topic.qos, topic.type_hash, opts);
  }

  template <typename T>
  Subscriber<T> Subscribe(
      const BoundTopic<T> &topic,
      ConsumePolicy policy = ConsumePolicy::kSequential) noexcept {
    if (!topic.path.valid()) return Subscriber<T>(UMX_ERR_INVALID);
    SubscribeOptions opts{};
    opts.consume = policy;
    return SubscribeTypedImpl<T>(topic.c_str(), topic.qos, topic.type_hash,
                                 opts);
  }

  template <typename T>
  Subscriber<T> Subscribe(const BoundTopic<T> &topic,
                          const SubscribeOptions &opts) noexcept {
    if (!topic.path.valid()) return Subscriber<T>(UMX_ERR_INVALID);
    return SubscribeTypedImpl<T>(topic.c_str(), topic.qos, topic.type_hash,
                                 opts);
  }

  template <typename T>
  Subscriber<T> Subscribe(
      const char *path, TopicQos qos = TopicQos{},
      ConsumePolicy policy = ConsumePolicy::kSequential) noexcept {
    SubscribeOptions opts{};
    opts.consume = policy;
    return SubscribeTypedImpl<T>(path, qos, TypeHash<T>(), opts);
  }

  template <typename T>
  Subscriber<T> Subscribe(const char *path, TopicQos qos,
                          const SubscribeOptions &opts) noexcept {
    return SubscribeTypedImpl<T>(path, qos, TypeHash<T>(), opts);
  }

  // ---- Variable-Length / Zero-Copy Bytes Pub/Sub (ZeroCopyRing) ----

  BytesPublisher AdvertiseBytes(const BytesTopic &topic) noexcept {
    return AdvertiseBytes(topic.path, topic.qos, topic.type_hash);
  }

  BytesPublisher AdvertiseBytes(const BoundBytesTopic &topic) noexcept {
    if (!topic.path.valid()) return BytesPublisher(UMX_ERR_INVALID);
    return AdvertiseBytes(topic.c_str(), topic.qos, topic.type_hash);
  }

  BytesPublisher AdvertiseBytes(const char *path,
                                BytesTopicQos qos = BytesTopicQos{},
                                uint32_t type_hash = 0u) noexcept;

  BytesSubscriber SubscribeBytes(
      const BytesTopic &topic,
      ConsumePolicy policy = ConsumePolicy::kSequential) noexcept {
    SubscribeOptions opts{};
    opts.consume = policy;
    return SubscribeBytes(topic.path, topic.qos, topic.type_hash, opts);
  }

  BytesSubscriber SubscribeBytes(const BytesTopic &topic,
                                 const SubscribeOptions &opts) noexcept {
    return SubscribeBytes(topic.path, topic.qos, topic.type_hash, opts);
  }

  BytesSubscriber SubscribeBytes(
      const BoundBytesTopic &topic,
      ConsumePolicy policy = ConsumePolicy::kSequential) noexcept {
    if (!topic.path.valid()) return BytesSubscriber(UMX_ERR_INVALID);
    SubscribeOptions opts{};
    opts.consume = policy;
    return SubscribeBytes(topic.c_str(), topic.qos, topic.type_hash, opts);
  }

  BytesSubscriber SubscribeBytes(const BoundBytesTopic &topic,
                                 const SubscribeOptions &opts) noexcept {
    if (!topic.path.valid()) return BytesSubscriber(UMX_ERR_INVALID);
    return SubscribeBytes(topic.c_str(), topic.qos, topic.type_hash, opts);
  }

  BytesSubscriber SubscribeBytes(
      const char *path, BytesTopicQos qos = BytesTopicQos{},
      uint32_t type_hash = 0u,
      ConsumePolicy policy = ConsumePolicy::kSequential) noexcept {
    SubscribeOptions opts{};
    opts.consume = policy;
    return SubscribeBytes(path, qos, type_hash, opts);
  }

  BytesSubscriber SubscribeBytes(const char *path, BytesTopicQos qos,
                                 uint32_t type_hash,
                                 const SubscribeOptions &opts) noexcept;

  // ---- Fixed-Size Large-Frame Zero-Copy Pub/Sub (FramePool, Mode C) ----

  FramePublisher AdvertiseFrames(const FrameTopic &topic) noexcept {
    return AdvertiseFrames(topic.path, topic.qos, topic.type_hash);
  }

  FramePublisher AdvertiseFrames(const BoundFrameTopic &topic) noexcept {
    if (!topic.path.valid()) return FramePublisher(UMX_ERR_INVALID);
    return AdvertiseFrames(topic.c_str(), topic.qos, topic.type_hash);
  }

  FramePublisher AdvertiseFrames(const char *path, FrameTopicQos qos,
                                 uint32_t type_hash = 0u) noexcept;

  FrameSubscriber SubscribeFrames(
      const FrameTopic &topic,
      ConsumePolicy policy = ConsumePolicy::kSequential) noexcept {
    return SubscribeFrames(topic.path, topic.qos, topic.type_hash, policy);
  }

  FrameSubscriber SubscribeFrames(
      const BoundFrameTopic &topic,
      ConsumePolicy policy = ConsumePolicy::kSequential) noexcept {
    if (!topic.path.valid()) return FrameSubscriber(UMX_ERR_INVALID);
    return SubscribeFrames(topic.c_str(), topic.qos, topic.type_hash, policy);
  }

  FrameSubscriber SubscribeFrames(
      const char *path, FrameTopicQos qos, uint32_t type_hash = 0u,
      ConsumePolicy policy = ConsumePolicy::kSequential) noexcept;

  // ---- Type-Erased Raw Pub/Sub (For Bridges & Tools) ----

  /// Attach a raw publisher to an already-existing topic (auto-detects mode/QoS).
  RawPublisher AdvertiseRaw(const char *path) noexcept;

  RawPublisher AdvertiseRaw(const char *path,
                            const RawChannelConfig &cfg) noexcept;

  /// Open an existing topic without knowing its type or channel mode.
  RawSubscriber SubscribeRaw(
      const char *path,
      ConsumePolicy policy = ConsumePolicy::kSequential) noexcept {
    SubscribeOptions opts{};
    opts.consume = policy;
    return SubscribeRaw(path, opts);
  }

  RawSubscriber SubscribeRaw(const char *path,
                             const SubscribeOptions &opts) noexcept;

  /// Open or create a typed-erased topic with explicit raw config (supports
  /// subscriber-first startup).
  RawSubscriber SubscribeRaw(
      const char *path, const RawChannelConfig &cfg,
      ConsumePolicy policy = ConsumePolicy::kSequential) noexcept {
    SubscribeOptions opts{};
    opts.consume = policy;
    return SubscribeRaw(path, cfg, opts);
  }

  RawSubscriber SubscribeRaw(const char *path, const RawChannelConfig &cfg,
                             const SubscribeOptions &opts) noexcept;

  // ---- Static Zero-Heap Buffer Registration (MCU / RTOS Mode) ----

  umx_err RegisterStaticInline(const char *path, void *buffer, size_t size,
                               const InlineRingConfig &cfg) noexcept;
  umx_err RegisterStaticZeroCopy(const char *path, void *buffer, size_t size,
                                 const ZeroCopyRingConfig &cfg) noexcept;
  umx_err RegisterStaticFramePool(const char *path, void *buffer, size_t size,
                                  const FramePoolConfig &cfg) noexcept;

  // ---- Topic Discovery & Cleanup ----

  /// Enumerate active intra-process and SHM topics in this node's domain whose
  /// path starts with `prefix` (nullptr or "/" lists all topics).
  /// Callback returns true to continue enumeration or false to stop early.
  umx_err ListTopics(const char *prefix, TopicListCallback cb,
                     void *ctx) const noexcept;

  /// Explicitly unlink an unused SHM backing file for `path` in this domain.
  umx_err UnlinkTopic(const char *path) const noexcept;

 private:
  umx_err OpenOrCreateInlineBacking(const char *path,
                                    const InlineRingConfig &cfg,
                                    detail::ChannelBacking **out) noexcept;
  umx_err OpenOrCreateZeroCopyBacking(const char *path,
                                      const ZeroCopyRingConfig &cfg,
                                      detail::ChannelBacking **out) noexcept;
  umx_err OpenOrCreateFramePoolBacking(const char *path,
                                       const FramePoolConfig &cfg,
                                       detail::ChannelBacking **out) noexcept;
  umx_err OpenExistingBacking(const char *path,
                              detail::ChannelBacking **out) noexcept;
  void TrackPinnedBacking(detail::ChannelBacking *b) noexcept;

  template <typename T>
  Publisher<T> AdvertiseTypedImpl(const char *path, const TopicQos &qos,
                                  uint32_t type_hash) noexcept {
    if (!valid()) return Publisher<T>(err_);
    InlineRingConfig cfg{};
    cfg.type_hash = type_hash;
    cfg.payload_size = static_cast<uint32_t>(sizeof(T));
    cfg.payload_align = static_cast<uint32_t>(alignof(T));
    cfg.queue_depth = qos.queue_depth;
    cfg.overflow = qos.overflow;
    cfg.durability = qos.durability;
    cfg.scope = qos.scope;
    cfg.encoding = qos.encoding;
    cfg.retention = qos.retention;

    detail::ChannelBacking *backing = nullptr;
    const umx_err rc = OpenOrCreateInlineBacking(path, cfg, &backing);
    if (rc != UMX_OK) return Publisher<T>(rc);

    InlineWriter writer;
    const umx_err brc =
        writer.Bind(detail::BackingInlineRing(backing), source_id_);
    if (brc != UMX_OK) {
      detail::ReleaseBacking(backing);
      return Publisher<T>(brc);
    }
    return Publisher<T>(backing, static_cast<InlineWriter &&>(writer));
  }

  template <typename T>
  Subscriber<T> SubscribeTypedImpl(const char *path, const TopicQos &qos,
                                   uint32_t type_hash,
                                   const SubscribeOptions &opts) noexcept {
    if (!valid()) return Subscriber<T>(err_);
    InlineRingConfig cfg{};
    cfg.type_hash = type_hash;
    cfg.payload_size = static_cast<uint32_t>(sizeof(T));
    cfg.payload_align = static_cast<uint32_t>(alignof(T));
    cfg.queue_depth = qos.queue_depth;
    cfg.overflow = qos.overflow;
    cfg.durability = qos.durability;
    cfg.scope = qos.scope;
    cfg.encoding = qos.encoding;
    cfg.retention = qos.retention;

    detail::ChannelBacking *backing = nullptr;
    const umx_err rc = OpenOrCreateInlineBacking(path, cfg, &backing);
    if (rc != UMX_OK) return Subscriber<T>(rc);

    InlineReader reader;
    const umx_err brc =
        reader.Bind(detail::BackingInlineRing(backing), opts);
    if (brc != UMX_OK) {
      detail::ReleaseBacking(backing);
      return Subscriber<T>(brc);
    }
    return Subscriber<T>(backing, static_cast<InlineReader &&>(reader));
  }

  ShmOpenOptions MakeShmOptions() const noexcept;

  struct PinnedListNode;

  char domain_[kMaxDomainLength + 1u]{};
#if UMX_ENABLE_SHM
  char shm_dir_[kMaxShmPathLength]{};
#endif
  uint32_t source_id_{0u};
  uint32_t shm_file_mode_{0600u};
  PinnedListNode *pinned_head_{nullptr};
  umx_err err_{UMX_OK};
};

}  // namespace umx
