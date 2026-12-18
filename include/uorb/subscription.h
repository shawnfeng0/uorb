#pragma once

#include <uorb/publication.h>
#include <uorb/uorb.h>

namespace uorb {

namespace detail {

/// CRTP base for subscription wrappers.
///
/// Derived classes can hide Updated() and Copy() to customize behavior.
/// Update() dispatches through CRTP so it calls the Derived versions
/// of Updated() and Copy() without virtual overhead.
template <const orb_metadata &meta, typename Derived>
class SubscriptionBase {
 public:
  using ValueType = typename msg::TypeMap<meta>::type;

  SubscriptionBase(const SubscriptionBase &) = delete;
  SubscriptionBase(SubscriptionBase &&) = delete;
  SubscriptionBase &operator=(const SubscriptionBase &) = delete;
  SubscriptionBase &operator=(SubscriptionBase &&) = delete;

  SubscriptionBase() noexcept = default;

  ~SubscriptionBase() { if (handle_._handle) orb_sub_destroy(&handle_); }

  bool Subscribe() {
    if (handle_._handle) {
      return true;
    }
    return orb_sub_create(&handle_, &meta) == ORB_OK;
  }

  orb_sub_t handle() {
    return Subscribe() ? handle_ : orb_sub_t{nullptr};
  }

  /// Return a borrowed uevent_source_t view for waiting on this subscription via uevent.
  uevent_source_t event_source() {
    return orb_sub_event_source(handle());
  }

  /// Check if there is a new update.
  bool Updated() { return Subscribe() && orb_sub_check_update(handle_); }

  /// Update the struct if new data is available.
  /// Dispatches to Derived::Updated() and Derived::Copy() via CRTP.
  bool Update(ValueType *dst) {
    return static_cast<Derived &>(*this).Updated() &&
           static_cast<Derived &>(*this).Copy(dst);
  }
  bool Update(ValueType &dst) { return Update(&dst); }

  /// Copy the struct unconditionally.
  bool Copy(ValueType *dst) { return Subscribe() && orb_sub_copy(handle_, dst) == ORB_OK; }
  bool Copy(ValueType &dst) { return Copy(&dst); }

 protected:
  orb_sub_t handle_ = ORB_SUB_INITIALIZER;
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
template <const orb_metadata &meta>
class Subscription : public detail::SubscriptionBase<meta, Subscription<meta>> {
 public:
  Subscription() noexcept = default;
};

/**
 * Subscription wrapper with embedded message storage.
 *
 * This is the recommended C++ helper for regular manual subscription loops:
 * poll/check for updates, call Update(), then read data().
 */
template <const orb_metadata &meta>
class SubscriptionData : public Subscription<meta> {
 public:
  using ValueType = typename msg::TypeMap<meta>::type;

  SubscriptionData() noexcept = default;

  using Subscription<meta>::Update;

  // update the embedded struct.
  bool Update() { return Subscription<meta>::Update(&data_); }

  const ValueType &data() const { return data_; }

 private:
  ValueType data_{};
};

}  // namespace uorb
