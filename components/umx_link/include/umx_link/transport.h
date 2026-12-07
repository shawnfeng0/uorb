/**
 * @file transport.h
 * Zero-OS pluggable byte-stream transport abstraction for umx_link.
 *
 * Implementations can wrap UART DMA rings, SPI/I2C bridges, POSIX fds, TCP/UDP
 * sockets, or deterministic fault-injecting test channels.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <umx/spsc_byte_ring.h>

namespace umx {
namespace link {

/// Minimal non-blocking byte-stream transport interface (zero OS headers).
class ByteTransport {
 public:
  virtual ~ByteTransport() noexcept = default;

  /// Non-blocking write of up to `len` bytes. Returns actual bytes accepted.
  virtual size_t Write(const uint8_t *data, size_t len) noexcept = 0;

  /// Non-blocking read of up to `max_len` bytes. Returns actual bytes read.
  virtual size_t Read(uint8_t *dst, size_t max_len) noexcept = 0;

  /// Optional flush hint (no-op by default).
  virtual bool Flush() noexcept { return true; }
};

/// Zero-OS, lock-free in-memory transport pairing two `umx::SpscByteRing`s.
/// Useful for MCU DMA ISR <-> Bridge wiring, dual-core shared SRAM UART pipes,
/// and zero-OS RTOS/unit tests.
class RingByteTransport final : public ByteTransport {
 public:
  RingByteTransport() noexcept = default;
  RingByteTransport(SpscByteRing *tx_ring, SpscByteRing *rx_ring) noexcept
      : tx_(tx_ring), rx_(rx_ring) {}

  void Attach(SpscByteRing *tx_ring, SpscByteRing *rx_ring) noexcept {
    tx_ = tx_ring;
    rx_ = rx_ring;
  }

  size_t Write(const uint8_t *data, size_t len) noexcept override {
    if (!tx_ || !data || len == 0u) return 0u;
    if (len <= tx_->capacity() &&
        tx_->WriteAll(data, static_cast<uint32_t>(len))) {
      return len;
    }
    size_t written = 0u;
    while (written < len) {
      uint32_t chunk = static_cast<uint32_t>(
          (len - written < 64u) ? (len - written) : 64u);
      while (chunk > 0u) {
        if (tx_->WriteAll(data + written, chunk)) {
          written += chunk;
          break;
        }
        chunk >>= 1u;
      }
      if (chunk == 0u) break;
    }
    return written;
  }

  size_t Read(uint8_t *dst, size_t max_len) noexcept override {
    if (!rx_ || !dst || max_len == 0u) return 0u;
    return rx_->Read(dst, max_len);
  }

 private:
  SpscByteRing *tx_{nullptr};
  SpscByteRing *rx_{nullptr};
};

}  // namespace link
}  // namespace umx
