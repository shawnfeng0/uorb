#pragma once

#include <umx/publication.h>
#include <umx/umx.h>

namespace umx {

namespace detail {

/// CRTP base for subscription wrappers.
///
/// Derived classes can hide Updated() and Copy() to customize behavior.
/// Update() dispatches through CRTP so it calls the Derived versions
/// of Updated() and Copy() without virtual overhead.
template <const umx_metadata &meta, typename Derived>
class SubscriptionBase {
 public:
  using ValueType = typename msg::TypeMap<meta>::type;

  SubscriptionBase(const SubscriptionBase &) = delete;
  SubscriptionBase(SubscriptionBase &&) = delete;
  SubscriptionBase &operator=(const SubscriptionBase &) = delete;
  SubscriptionBase &operator=(SubscriptionBase &&) = delete;

  explicit SubscriptionBase(uint8_t instance = 0) noexcept : instance_(instance) {}

  ~SubscriptionBase() { if (handle_._handle) umx_sub_destroy(&handle_); }

  bool Subscribe() {
    if (handle_._handle) {
      return true;
    }
    return umx_sub_create_multi(&handle_, &meta, instance_) == UMX_OK;
  }

  umx_sub_t handle() {
    return Subscribe() ? handle_ : umx_sub_t{nullptr};
  }

  /// Return a borrowed umx_ev_source_t view for waiting on this subscription via umx_ev.
  umx_ev_source_t event_source() {
    return umx_sub_event_source(handle());
  }

  /// Check if there is a new update.
  bool Updated() { return Subscribe() && umx_sub_check_update(handle_); }

  /// Cumulative number of samples dropped (overrun) before this subscriber read them.
  uint64_t dropped_count() const {
    return handle_._handle ? umx_sub_dropped_count(handle_) : 0;
  }

  /// Update the struct if new data is available.
  /// Dispatches to Derived::Updated() and Derived::Copy() via CRTP.
  bool Update(ValueType *dst) {
    return static_cast<Derived &>(*this).Updated() &&
           static_cast<Derived &>(*this).Copy(dst);
  }
  bool Update(ValueType &dst) { return Update(&dst); }

  /// Copy the struct unconditionally.
  bool Copy(ValueType *dst) { return Subscribe() && umx_sub_copy(handle_, dst) == UMX_OK; }
  bool Copy(ValueType &dst) { return Copy(&dst); }

 protected:
  const uint8_t instance_{0};
  umx_sub_t handle_ = UMX_SUB_INITIALIZER;
};

}  // namespace detail

/**
 * Lightweight C++ subscription wrapper.
 *
 * Use Subscription when the destination message storage is managed by the
 * caller. For the common case where the subscription owns one reusable message
 * object, prefer SubscriptionData. Use EventLoop when callbacks are preferable
 * to manual polling.
 */
template <const umx_metadata &meta>
class Subscription : public detail::SubscriptionBase<meta, Subscription<meta>> {
  using Base = detail::SubscriptionBase<meta, Subscription<meta>>;

 public:
  explicit Subscription(uint8_t instance = 0) noexcept : Base(instance) {}
};

/**
 * Subscription wrapper with embedded message storage.
 *
 * This is the recommended C++ helper for regular manual subscription loops:
 * poll/check for updates, call Update(), then read data().
 */
template <const umx_metadata &meta>
class SubscriptionData : public Subscription<meta> {
 public:
  using ValueType = typename msg::TypeMap<meta>::type;

  explicit SubscriptionData(uint8_t instance = 0) noexcept : Subscription<meta>(instance) {}

  using Subscription<meta>::Update;

  // update the embedded struct.
  bool Update() { return Subscription<meta>::Update(&data_); }

  const ValueType &data() const { return data_; }

 private:
  ValueType data_{};
};

}  // namespace umx
