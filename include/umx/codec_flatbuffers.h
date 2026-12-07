/**
 * @file codec_flatbuffers.h
 * Tier 3: Opt-in zero-copy Standard IDL adapter for FlatBuffers over UMX
 * ZeroCopyRing (`BytesPublisher` / `BytesSubscriber` / `BytesView`).
 *
 * Key properties:
 *   - ZERO mandatory dependency on FlatBuffers in `libumx.a`; automatically
 *     wires to `<flatbuffers/flatbuffers.h>` when installed or when
 *     `UMX_USE_FLATBUFFERS` is defined.
 *   - Read side (`TypedBytesView<Table>`): **0 copy, 0 malloc** — runs
 *     zero-trust `Verifier` directly on the shared `BytesView` slice before
 *     exposing `const Table *` via `operator->()` / `get()`. Corrupted or
 *     truncated SHM/link payloads return `UMX_ERR_CORRUPTED`.
 *   - Write side (`PublishFlatBuffer` / `FlatBufferPublisher<Table>`): copies
 *     finished FlatBuffer bytes directly into a `BytesLoan` (or uses
 *     `LoanBytes` + `Send` Shrink-on-Send), stamping `Encoding::kFlatBuffers`
 *     and compile-time `TypeHash`.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include <type_traits>
#include <utility>

#include <umx/node.h>
#include <umx/topic.h>

#if !defined(UMX_HAS_FLATBUFFERS)
#if defined(UMX_USE_FLATBUFFERS)
#define UMX_HAS_FLATBUFFERS 1
#elif defined(__has_include)
#if __has_include(<flatbuffers/flatbuffers.h>)
#define UMX_HAS_FLATBUFFERS 1
#else
#define UMX_HAS_FLATBUFFERS 0
#endif
#else
#define UMX_HAS_FLATBUFFERS 0
#endif
#endif

#if UMX_HAS_FLATBUFFERS
#include <flatbuffers/flatbuffers.h>
#endif

namespace umx {

// ============================================================================
// Customization Point: FlatBufferTraits<Table>
// ============================================================================

/// Default traits automatically bind to real FlatBuffers generated tables when
/// `<flatbuffers/flatbuffers.h>` is available; can also be specialized for
/// custom verifiers or size-prefixed FlatBuffer schemas.
template <typename Table, typename Enable = void>
struct FlatBufferTraits {
  static constexpr uint32_t kTypeHash = detail::TypeHashEval<Table>::kValue;

#if UMX_HAS_FLATBUFFERS
  static bool Verify(const uint8_t *buf, size_t len) noexcept {
    if (!buf || len == 0u) return false;
    flatbuffers::Verifier v(buf, len);
    return v.VerifyBuffer<Table>(nullptr);
  }

  static const Table *GetRoot(const uint8_t *buf) noexcept {
    return flatbuffers::GetRoot<Table>(buf);
  }
#endif
};

// ============================================================================
// Zero-Copy, Zero-Malloc Verified Read Handle: TypedBytesView<Table>
// ============================================================================

/// Move-only RAII zero-copy view over a verified FlatBuffers root `Table`.
/// Holds the underlying `BytesView` lease directly into SHM / ByteArena so the
/// memory remains pinned and immutable with zero heap allocation or copy.
template <typename Table>
class TypedBytesView {
 public:
  TypedBytesView() noexcept = default;
  ~TypedBytesView() noexcept { Release(); }

  TypedBytesView(const TypedBytesView &) = delete;
  TypedBytesView &operator=(const TypedBytesView &) = delete;

  TypedBytesView(TypedBytesView &&other) noexcept
      : view_(static_cast<BytesView &&>(other.view_)), root_(other.root_) {
    other.root_ = nullptr;
  }

  TypedBytesView &operator=(TypedBytesView &&other) noexcept {
    if (this != &other) {
      Release();
      view_ = static_cast<BytesView &&>(other.view_);
      root_ = other.root_;
      other.root_ = nullptr;
    }
    return *this;
  }

  bool valid() const noexcept { return view_.valid() && root_ != nullptr; }
  explicit operator bool() const noexcept { return valid(); }

  const Table *get() const noexcept { return root_; }
  const Table *operator->() const noexcept { return root_; }
  const Table &operator*() const noexcept { return *root_; }

  const BytesView &raw_view() const noexcept { return view_; }
  const uint8_t *bytes() const noexcept { return view_.bytes(); }
  uint32_t size() const noexcept { return view_.size(); }
  const SampleMeta &meta() const noexcept { return view_.meta(); }

  void Release() noexcept {
    root_ = nullptr;
    view_.Release();
  }

  /// Wrap and verify an existing `BytesView` in zero-copy fashion.
  /// Returns UMX_ERR_CORRUPTED if FlatBuffers Verifier rejects the payload.
  static umx_err VerifyAndAdopt(BytesView &&raw,
                                TypedBytesView<Table> *out) noexcept {
    if (!out) return UMX_ERR_INVALID;
    out->Release();
    if (!raw.valid()) return UMX_ERR_INVALID;
    if (!FlatBufferTraits<Table>::Verify(raw.bytes(), raw.size())) {
      raw.Release();
      return UMX_ERR_CORRUPTED;
    }
    const Table *root = FlatBufferTraits<Table>::GetRoot(raw.bytes());
    if (!root) {
      raw.Release();
      return UMX_ERR_CORRUPTED;
    }
    out->view_ = static_cast<BytesView &&>(raw);
    out->root_ = root;
    return UMX_OK;
  }

 private:
  BytesView view_{};
  const Table *root_{nullptr};
};

// ============================================================================
// FlatBufferTopic<Table>, FlatBufferPublisher<Table>, FlatBufferSubscriber<Table>
// ============================================================================

template <typename Table>
struct FlatBufferTopic {
  using TableType = Table;

  const char *path;
  BytesTopicQos qos;
  uint32_t type_hash;

  constexpr explicit FlatBufferTopic(
      const char *p, BytesTopicQos q = DefaultQos(),
      uint32_t hash = FlatBufferTraits<Table>::kTypeHash) noexcept
      : path(p), qos(q), type_hash(hash) {}

  static constexpr BytesTopicQos DefaultQos() noexcept {
    BytesTopicQos q{};
    q.encoding = Encoding::kFlatBuffers;
    return q;
  }
};

template <typename Table>
class FlatBufferPublisher {
 public:
  FlatBufferPublisher() noexcept = default;
  explicit FlatBufferPublisher(BytesPublisher &&pub) noexcept
      : pub_(static_cast<BytesPublisher &&>(pub)) {}

  bool valid() const noexcept { return pub_.valid(); }
  explicit operator bool() const noexcept { return valid(); }
  umx_err error() const noexcept { return pub_.error(); }
  void Close() noexcept { pub_.Close(); }

  /// Publish a finished FlatBuffer byte span into the ZeroCopyRing.
  umx_err PublishBuffer(const uint8_t *buf, uint32_t len,
                        uint64_t stamp_ns = 0u, uint16_t flags = 0u) noexcept {
    if (!valid()) return pub_.error();
    if (!buf || len == 0u) return UMX_ERR_INVALID;
    return pub_.Publish(buf, len, stamp_ns, flags);
  }

#if UMX_HAS_FLATBUFFERS
  /// Publish directly from a finished `flatbuffers::FlatBufferBuilder`.
  umx_err PublishBuilder(const flatbuffers::FlatBufferBuilder &fbb,
                         uint64_t stamp_ns = 0u, uint16_t flags = 0u) noexcept {
    return PublishBuffer(fbb.GetBufferPointer(),
                         static_cast<uint32_t>(fbb.GetSize()), stamp_ns, flags);
  }
#endif

  /// Borrow a contiguous SHM/ByteArena slice for zero-copy custom/direct encoding.
  BytesLoan LoanBytes(uint32_t size) noexcept { return pub_.LoanBytes(size); }

  uint32_t SubscriberCount() const noexcept { return pub_.SubscriberCount(); }

 private:
  BytesPublisher pub_{};
};

template <typename Table>
class FlatBufferSubscriber {
 public:
  FlatBufferSubscriber() noexcept = default;
  explicit FlatBufferSubscriber(BytesSubscriber &&sub) noexcept
      : sub_(static_cast<BytesSubscriber &&>(sub)) {}

  bool valid() const noexcept { return sub_.valid(); }
  explicit operator bool() const noexcept { return valid(); }
  umx_err error() const noexcept { return sub_.error(); }
  void Close() noexcept { sub_.Close(); }

  void SetMaxAgeNs(uint64_t max_age_ns) noexcept {
    sub_.SetMaxAgeNs(max_age_ns);
  }
  uint64_t max_age_ns() const noexcept { return sub_.max_age_ns(); }
  uint64_t expired_count() const noexcept { return sub_.expired_count(); }
  uint64_t dropped_count() const noexcept { return sub_.dropped_count(); }
  uint32_t group_id() const noexcept { return sub_.group_id(); }
  bool is_strict() const noexcept { return sub_.is_strict(); }

  bool HasData() const noexcept { return sub_.HasData(); }
  umx_err WaitForData(int64_t timeout_ns,
                      const std::atomic<bool> *cancel = nullptr) const noexcept {
    return sub_.WaitForData(timeout_ns, cancel);
  }

  /// Zero-copy, zero-malloc read with FlatBuffers Verifier boundary validation.
  umx_err TryTakeView(TypedBytesView<Table> *out_view) noexcept {
    if (!out_view) return UMX_ERR_INVALID;
    BytesView raw;
    const umx_err rc = sub_.TryTakeView(&raw);
    if (rc != UMX_OK) return rc;
    return TypedBytesView<Table>::VerifyAndAdopt(
        static_cast<BytesView &&>(raw), out_view);
  }

  umx_err TakeView(TypedBytesView<Table> *out_view, int64_t timeout_ns = -1,
                   const std::atomic<bool> *cancel = nullptr) noexcept {
    if (!out_view) return UMX_ERR_INVALID;
    BytesView raw;
    const umx_err rc = sub_.TakeView(&raw, timeout_ns, cancel);
    if (rc != UMX_OK) return rc;
    return TypedBytesView<Table>::VerifyAndAdopt(
        static_cast<BytesView &&>(raw), out_view);
  }

  WaitChannelItem MakeWaitItem() const noexcept { return sub_.MakeWaitItem(); }

 private:
  BytesSubscriber sub_{};
};

template <typename Table>
inline FlatBufferPublisher<Table> AdvertiseFlatBuffer(
    Node &node, const FlatBufferTopic<Table> &topic) noexcept {
  return FlatBufferPublisher<Table>(
      node.AdvertiseBytes(topic.path, topic.qos, topic.type_hash));
}

template <typename Table>
inline FlatBufferSubscriber<Table> SubscribeFlatBuffer(
    Node &node, const FlatBufferTopic<Table> &topic,
    const SubscribeOptions &opts = SubscribeOptions{}) noexcept {
  return FlatBufferSubscriber<Table>(
      node.SubscribeBytes(topic.path, topic.qos, topic.type_hash, opts));
}

/// Free zero-copy helper for users who already hold a `BytesSubscriber`.
template <typename Table>
inline umx_err TryTakeFlatView(BytesSubscriber &sub,
                               TypedBytesView<Table> *out_view) noexcept {
  BytesView raw;
  const umx_err rc = sub.TryTakeView(&raw);
  if (rc != UMX_OK) return rc;
  return TypedBytesView<Table>::VerifyAndAdopt(
      static_cast<BytesView &&>(raw), out_view);
}

}  // namespace umx
