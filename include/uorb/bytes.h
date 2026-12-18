/**
 * @file bytes.h
 * Header-only C++14 RAII wrappers for uORB variable-length byte-stream topics.
 *
 * Compatible with -fno-exceptions and -fno-rtti (zero virtual dispatch, zero STL).
 */

#pragma once

#ifdef __cplusplus

#include <uorb/uorb.h>

#include <cstddef>
#include <cstdint>

namespace uorb {

/**
 * Move-only RAII guard for a writer-side byte-frame loan (orb_bytes_loan_t).
 *
 * Automatically cancels the reservation in its destructor if Send() was not called.
 */
class BytesLoan {
 public:
  BytesLoan() noexcept = default;
  explicit BytesLoan(orb_bytes_loan_t raw) noexcept : raw_(raw) {}

  BytesLoan(const BytesLoan &) = delete;
  BytesLoan &operator=(const BytesLoan &) = delete;

  BytesLoan(BytesLoan &&other) noexcept : raw_(other.raw_) {
    other.raw_ = ORB_BYTES_LOAN_INITIALIZER;
  }

  BytesLoan &operator=(BytesLoan &&other) noexcept {
    if (this != &other) {
      Cancel();
      raw_ = other.raw_;
      other.raw_ = ORB_BYTES_LOAN_INITIALIZER;
    }
    return *this;
  }

  ~BytesLoan() { Cancel(); }

  explicit operator bool() const noexcept { return raw_._dev != nullptr; }

  void *data() noexcept { return raw_.data; }
  const void *data() const noexcept { return raw_.data; }
  size_t capacity() const noexcept { return raw_.capacity; }

  orb_err Send(size_t actual_len) noexcept { return orb_pub_loan_send(&raw_, actual_len); }

  void Cancel() noexcept { orb_pub_loan_cancel(&raw_); }

  orb_bytes_loan_t *native_handle() noexcept { return &raw_; }

 private:
  orb_bytes_loan_t raw_ = ORB_BYTES_LOAN_INITIALIZER;
};

/**
 * Typed C++ publisher wrapper for a variable-length byte-stream topic (ORB_DEFINE_BYTES).
 */
template <const orb_metadata &meta>
class BytesPublication {
 public:
  BytesPublication() noexcept = default;
  ~BytesPublication() {
    if (handle_._handle) {
      orb_pub_destroy(&handle_);
    }
  }

  BytesPublication(const BytesPublication &) = delete;
  BytesPublication &operator=(const BytesPublication &) = delete;

  bool Advertise() noexcept {
    if (handle_._handle) {
      return true;
    }
    return orb_pub_create(&handle_, &meta) == ORB_OK;
  }

  orb_err Publish(const void *data, size_t len) noexcept {
    if (!handle_._handle) {
      const orb_err err = orb_pub_create(&handle_, &meta);
      if (err != ORB_OK) {
        return err;
      }
    }
    return orb_pub_publish_bytes(handle_, data, len);
  }

  orb_err Loan(size_t max_len, BytesLoan *out_loan) noexcept {
    if (!out_loan) {
      return ORB_ERR_INVALID;
    }
    out_loan->Cancel();
    if (!handle_._handle) {
      const orb_err err = orb_pub_create(&handle_, &meta);
      if (err != ORB_OK) {
        return err;
      }
    }
    return orb_pub_loan_bytes(handle_, max_len, out_loan->native_handle());
  }

  orb_pub_t handle() noexcept { return Advertise() ? handle_ : orb_pub_t{nullptr}; }

 private:
  orb_pub_t handle_ = ORB_PUB_INITIALIZER;
};

/**
 * Multi-instance C++ publisher wrapper for a variable-length byte-stream topic.
 */
template <const orb_metadata &meta>
class BytesPublicationMulti {
 public:
  BytesPublicationMulti() noexcept = default;
  ~BytesPublicationMulti() {
    if (handle_._handle) {
      orb_pub_destroy(&handle_);
    }
  }

  BytesPublicationMulti(const BytesPublicationMulti &) = delete;
  BytesPublicationMulti &operator=(const BytesPublicationMulti &) = delete;

  bool Advertise() noexcept {
    if (handle_._handle) {
      return true;
    }
    return orb_pub_create_multi(&handle_, &meta, &instance_) == ORB_OK;
  }

  orb_err Publish(const void *data, size_t len) noexcept {
    if (!handle_._handle) {
      const orb_err err = orb_pub_create_multi(&handle_, &meta, &instance_);
      if (err != ORB_OK) {
        return err;
      }
    }
    return orb_pub_publish_bytes(handle_, data, len);
  }

  orb_err Loan(size_t max_len, BytesLoan *out_loan) noexcept {
    if (!out_loan) {
      return ORB_ERR_INVALID;
    }
    out_loan->Cancel();
    if (!handle_._handle) {
      const orb_err err = orb_pub_create_multi(&handle_, &meta, &instance_);
      if (err != ORB_OK) {
        return err;
      }
    }
    return orb_pub_loan_bytes(handle_, max_len, out_loan->native_handle());
  }

  unsigned int instance() const noexcept { return instance_; }

 private:
  orb_pub_t handle_ = ORB_PUB_INITIALIZER;
  unsigned int instance_{0};
};

/**
 * C++ subscriber wrapper for a variable-length byte-stream topic (ORB_DEFINE_BYTES).
 */
template <const orb_metadata &meta>
class BytesSubscription {
 public:
  explicit BytesSubscription(uint8_t instance = 0) noexcept : instance_(instance) {}
  ~BytesSubscription() {
    if (handle_._handle) {
      orb_sub_destroy(&handle_);
    }
  }

  BytesSubscription(const BytesSubscription &) = delete;
  BytesSubscription &operator=(const BytesSubscription &) = delete;

  bool Subscribe() noexcept {
    if (handle_._handle) {
      return true;
    }
    return orb_sub_create_multi(&handle_, &meta, instance_) == ORB_OK;
  }

  orb_sub_t handle() noexcept { return Subscribe() ? handle_ : orb_sub_t{nullptr}; }

  uevent_source_t event_source() noexcept { return orb_sub_event_source(handle()); }

  bool Updated() noexcept { return Subscribe() && orb_sub_check_update(handle_); }

  orb_err Copy(void *dst, size_t dst_cap, size_t *out_len) noexcept {
    if (!Subscribe()) {
      return ORB_ERR_NO_MEM;
    }
    return orb_sub_copy_bytes(handle_, dst, dst_cap, out_len);
  }

  bool Update(void *dst, size_t dst_cap, size_t *out_len) noexcept {
    return Updated() && (orb_sub_copy_bytes(handle_, dst, dst_cap, out_len) == ORB_OK);
  }

 private:
  const uint8_t instance_{0};
  orb_sub_t handle_ = ORB_SUB_INITIALIZER;
};

}  // namespace uorb

#endif
