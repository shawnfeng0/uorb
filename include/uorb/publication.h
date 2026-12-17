#pragma once

#include <uorb/uorb.h>

namespace uorb {

/**
 * Lightweight C++ publisher wrapper for a single topic instance.
 *
 * Use Publication when the message storage is managed by the caller. For the
 * common case where the publisher owns one reusable message object, prefer
 * PublicationData.
 */
template <const orb_metadata &meta>
class Publication {
 public:
  using ValueType = typename msg::TypeMap<meta>::type;
  using Type = ValueType;

  Publication() noexcept = default;
  Publication(const Publication &) = delete;
  Publication(Publication &&) = delete;
  Publication &operator=(const Publication &) = delete;
  Publication &operator=(Publication &&) = delete;
  ~Publication() { if (handle_._handle) orb_pub_destroy(&handle_); }

  /// Eagerly create the underlying publication handle (idempotent).
  orb_err Advertise() {
    if (handle_._handle) {
      return ORB_OK;
    }
    return orb_pub_create(&handle_, &meta);
  }

  /// Return the underlying C publication handle (advertising lazily if needed).
  orb_pub_t handle() {
    return (Advertise() == ORB_OK) ? handle_ : orb_pub_t{nullptr};
  }

  /**
   * Publish the struct
   * @param data The uORB message struct we are updating.
   * @return ORB_OK on success, error code otherwise.
   */
  orb_err Publish(const ValueType &data) {
    orb_err err = Advertise();
    if (err != ORB_OK) return err;

    return orb_pub_publish(handle_, &data);
  }

 private:
  orb_pub_t handle_ = ORB_PUB_INITIALIZER;
};

/**
 * Publisher wrapper with embedded message storage.
 *
 * This is the recommended C++ helper for regular single-instance publishing:
 * fill data(), then call Publish().
 */
template <const orb_metadata &meta>
class PublicationData : public Publication<meta> {
 public:
  using ValueType = typename msg::TypeMap<meta>::type;
  using Type = ValueType;

  PublicationData() noexcept = default;

  using Publication<meta>::Publish;

  ValueType &data() { return data_; }
  const ValueType &data() const { return data_; }

  // Publishes the embedded struct.
  orb_err Publish() { return Publication<meta>::Publish(data_); }

 private:
  ValueType data_{};
};

}  // namespace uorb
