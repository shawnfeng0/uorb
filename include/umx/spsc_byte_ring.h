/**
 * @file spsc_byte_ring.h
 * Zero-synchronization-primitive lock-free SPSC contiguous BipBuffer byte ring
 * (32-bit atomics only, Cortex-M3 / ARMv7-M safe, zero heap, zero OS headers).
 *
 * Designed for UART/SPI DMA buffers, `umx_link` framing/transport pipelines,
 * and deterministic fault-injection queues.
 *
 * Key property (inspired by zeroring::detail::SpscCore):
 *   Uses monotonic 32-bit lap indices (`in_`, `last_`, `out_`) over a
 *   power-of-two byte buffer so contiguous reservations up to 100% of
 *   `capacity` succeed even when wrapping on an empty ring (eliminating
 *   the classic BipBuffer empty-queue `need > cap/2` deadlock).
 */

#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include <atomic>

#include <umx_pal/pal.h>

namespace umx {

struct ByteWriteSpan {
  uint8_t *data{nullptr};
  uint32_t capacity{0u};
  uint32_t start_index{0u};
  bool wrapped{false};

  bool valid() const noexcept { return data != nullptr && capacity > 0u; }
  explicit operator bool() const noexcept { return valid(); }
};

struct ByteReadSpan {
  const uint8_t *data{nullptr};
  uint32_t size{0u};
  uint32_t base_out{0u};

  bool valid() const noexcept { return data != nullptr && size > 0u; }
  explicit operator bool() const noexcept { return valid(); }
};

class SpscByteRing {
 public:
  static constexpr uint32_t kMaxCapacity = uint32_t{1u} << 30u;

  SpscByteRing() noexcept = default;
  SpscByteRing(uint8_t *storage, uint32_t capacity) noexcept {
    (void)Init(storage, capacity);
  }

  SpscByteRing(const SpscByteRing &) = delete;
  SpscByteRing &operator=(const SpscByteRing &) = delete;

  /// Attach to caller-provided buffer. `capacity` must be a power of 2 in [2, 2^30].
  bool Init(uint8_t *storage, uint32_t capacity) noexcept {
    if (!storage || capacity < 2u || capacity > kMaxCapacity ||
        (capacity & (capacity - 1u)) != 0u) {
      storage_ = nullptr;
      capacity_ = 0u;
      mask_ = 0u;
      return false;
    }
    storage_ = storage;
    capacity_ = capacity;
    mask_ = capacity - 1u;
    Reset();
    return true;
  }

  /// Reset indices (caller must ensure producer and consumer are quiescent).
  void Reset() noexcept {
    in_.store(0u, std::memory_order_relaxed);
    last_.store(0u, std::memory_order_relaxed);
    out_.store(0u, std::memory_order_relaxed);
    cached_out_ = 0u;
    cached_in_ = 0u;
    cached_last_ = 0u;
  }

  bool valid() const noexcept { return storage_ != nullptr && capacity_ >= 2u; }
  explicit operator bool() const noexcept { return valid(); }
  uint32_t capacity() const noexcept { return capacity_; }

  bool Empty() const noexcept {
    if (!valid()) return true;
    return in_.load(std::memory_order_acquire) ==
           out_.load(std::memory_order_acquire);
  }

  /// Approximate total unread bytes currently buffered (safe from either side).
  uint32_t ReadableBytes() const noexcept {
    if (!valid()) return 0u;
    const uint32_t out = out_.load(std::memory_order_acquire);
    const uint32_t in = in_.load(std::memory_order_acquire);
    if (out == in) {
      return 0u;
    }
    if (((out ^ in) & ~mask_) == 0u || in == NextLap(out)) {
      return in - out;
    }
    const uint32_t last = last_.load(std::memory_order_relaxed);
    const uint32_t head_len = in - NextLap(out);
    if (out != last) {
      return (last - out) + head_len;
    }
    return head_len;
  }

  /// Producer-only: reserve a contiguous writable slice of `need` bytes
  /// (`1 <= need <= capacity()`). Returns invalid span if insufficient room.
  ByteWriteSpan Reserve(uint32_t need) noexcept {
    ByteWriteSpan span{};
    if (!valid() || need == 0u || need > capacity_) {
      return span;
    }
    const uint32_t in = in_.load(std::memory_order_relaxed);
    if (TryPlanReserve(in, cached_out_, need, &span)) {
      return span;
    }
    cached_out_ = out_.load(std::memory_order_acquire);
    if (TryPlanReserve(in, cached_out_, need, &span)) {
      return span;
    }
    return ByteWriteSpan{};
  }

  /// Producer-only: publish `actual_len` (<= span.capacity) bytes from a
  /// previous Reserve() call (supports Shrink-on-Commit; actual_len == 0 aborts).
  void Commit(const ByteWriteSpan &span, uint32_t actual_len) noexcept {
    if (!valid() || !span.valid() || actual_len == 0u ||
        actual_len > span.capacity) {
      return;
    }
    if (UMX_UNLIKELY(span.wrapped)) {
      last_.store(span.start_index, std::memory_order_relaxed);
      in_.store(NextLap(span.start_index) + actual_len,
                std::memory_order_release);
    } else {
      if (UMX_UNLIKELY((span.start_index & mask_) == 0u)) {
        last_.store(span.start_index, std::memory_order_relaxed);
      }
      in_.store(span.start_index + actual_len, std::memory_order_release);
    }
  }

  /// Producer-only convenience: write all `len` bytes contiguously or fail.
  bool WriteAll(const void *src, uint32_t len) noexcept {
    if (len == 0u) return valid();
    if (!src) return false;
    ByteWriteSpan span = Reserve(len);
    if (!span) return false;
    ::memcpy(span.data, src, len);
    Commit(span, len);
    return true;
  }

  /// Producer-only stream write: writes as many bytes as currently fit (may
  /// split across buffer wrap) and returns total bytes written.
  uint32_t WriteStream(const void *src, uint32_t len) noexcept {
    if (!valid() || !src || len == 0u) return 0u;
    const auto *bytes = static_cast<const uint8_t *>(src);
    uint32_t written = 0u;
    for (int pass = 0; pass < 2 && written < len; ++pass) {
      const uint32_t rem = len - written;
      const uint32_t avail = ContiguousWritable();
      if (avail == 0u) break;
      const uint32_t chunk = rem < avail ? rem : avail;
      ByteWriteSpan span = Reserve(chunk);
      if (!span) break;
      ::memcpy(span.data, bytes + written, chunk);
      Commit(span, chunk);
      written += chunk;
    }
    return written;
  }

  /// Consumer-only: inspect next contiguous readable slice without copying.
  ByteReadSpan Peek() noexcept {
    ByteReadSpan span{};
    if (!valid()) return span;

    const uint32_t cur = out_.load(std::memory_order_relaxed);
    uint32_t in = cached_in_;
    uint32_t last = cached_last_;
    if (cur == in) {
      in = in_.load(std::memory_order_acquire);
      cached_in_ = in;
      if (cur == in) {
        return span;
      }
      last = last_.load(std::memory_order_relaxed);
      cached_last_ = last;
    }

    const uint32_t cp = cur & mask_;
    if (UMX_LIKELY(((cur ^ in) & ~mask_) == 0u || in == NextLap(cur))) {
      span.data = storage_ + cp;
      span.size = in - cur;
      span.base_out = cur;
      return span;
    }
    if (cur != last) {
      span.data = storage_ + cp;
      span.size = last - cur;
      span.base_out = cur;
      return span;
    }
    const uint32_t head_len = in - NextLap(cur);
    if (head_len == 0u) {
      return span;
    }
    span.data = storage_;
    span.size = head_len;
    span.base_out = NextLap(cur);
    return span;
  }

  /// Consumer-only: release `len` (<= span.size) bytes from a previous Peek().
  void Consume(const ByteReadSpan &span, uint32_t len) noexcept {
    if (!valid() || !span.valid() || len == 0u || len > span.size) {
      return;
    }
    out_.store(span.base_out + len, std::memory_order_release);
  }

  /// Consumer-only convenience: copy up to `max_len` bytes into `dst` (crossing
  /// wrap boundary if needed) and return total bytes read.
  uint32_t Read(void *dst, uint32_t max_len) noexcept {
    if (!valid() || !dst || max_len == 0u) return 0u;
    auto *out_bytes = static_cast<uint8_t *>(dst);
    uint32_t total = 0u;
    for (int pass = 0; pass < 2 && total < max_len; ++pass) {
      ByteReadSpan span = Peek();
      if (!span) break;
      const uint32_t take =
          (max_len - total) < span.size ? (max_len - total) : span.size;
      ::memcpy(out_bytes + total, span.data, take);
      Consume(span, take);
      total += take;
    }
    return total;
  }

 private:
  uint32_t NextLap(uint32_t idx) const noexcept {
    return (idx & ~mask_) + capacity_;
  }

  uint32_t ContiguousWritable() noexcept {
    const uint32_t in = in_.load(std::memory_order_relaxed);
    cached_out_ = out_.load(std::memory_order_acquire);
    const uint32_t out = cached_out_;
    const uint32_t pos = in & mask_;
    if (in == out) {
      const uint32_t tail = capacity_ - pos;
      return tail > 0u ? tail : capacity_;
    }
    if (((in ^ out) & ~mask_) == 0u) {
      const uint32_t tail = capacity_ - pos;
      if (tail > 0u) return tail;
      return out & mask_;
    }
    const uint32_t next_lap = NextLap(out);
    const uint32_t out_pos = out & mask_;
    if (in == next_lap) {
      return out_pos;
    }
    const uint32_t head_used = in - next_lap;
    if (head_used >= capacity_) return 0u;
    return (out == last_.load(std::memory_order_relaxed))
               ? (capacity_ - head_used)
               : (out_pos > head_used ? (out_pos - head_used) : 0u);
  }

  bool TryPlanReserve(uint32_t in, uint32_t out, uint32_t need,
                      ByteWriteSpan *out_span) const noexcept {
    const uint32_t pos = in & mask_;
    // Case A: empty ring -> full [0, capacity_) is available.
    if (in == out) {
      if (UMX_LIKELY(capacity_ - pos >= need)) {
        out_span->data = storage_ + pos;
        out_span->capacity = need;
        out_span->start_index = in;
        out_span->wrapped = false;
        return true;
      }
      out_span->data = storage_;
      out_span->capacity = need;
      out_span->start_index = in;
      out_span->wrapped = true;
      return true;
    }

    // Case B: same lap (out_pos < pos).
    if (UMX_LIKELY(((in ^ out) & ~mask_) == 0u)) {
      if (UMX_LIKELY(capacity_ - pos >= need)) {
        out_span->data = storage_ + pos;
        out_span->capacity = need;
        out_span->start_index = in;
        out_span->wrapped = false;
        return true;
      }
      const uint32_t out_pos = out & mask_;
      if (out_pos >= need) {
        out_span->data = storage_;
        out_span->capacity = need;
        out_span->start_index = in;
        out_span->wrapped = true;
        return true;
      }
      return false;
    }

    // Case C: producer already crossed into next lap ahead of consumer.
    const uint32_t next_lap = NextLap(out);
    const uint32_t out_pos = out & mask_;
    if (in == next_lap) {
      if (out_pos >= need) {
        out_span->data = storage_;
        out_span->capacity = need;
        out_span->start_index = in;
        out_span->wrapped = false;
        return true;
      }
      return false;
    }

    const uint32_t head_used = in - next_lap;
    if (UMX_UNLIKELY(head_used >= capacity_)) {
      return false;
    }
    const uint32_t avail = (out == last_.load(std::memory_order_relaxed))
                               ? (capacity_ - head_used)
                               : (out_pos > head_used ? (out_pos - head_used) : 0u);
    if (avail >= need) {
      out_span->data = storage_ + head_used;
      out_span->capacity = need;
      out_span->start_index = in;
      out_span->wrapped = false;
      return true;
    }
    return false;
  }

  uint8_t *storage_{nullptr};
  uint32_t capacity_{0u};
  uint32_t mask_{0u};

  alignas(pal::kCacheLineSize) std::atomic<uint32_t> in_{0u};
  std::atomic<uint32_t> last_{0u};
  uint32_t cached_out_{0u};

  alignas(pal::kCacheLineSize) std::atomic<uint32_t> out_{0u};
  uint32_t cached_in_{0u};
  uint32_t cached_last_{0u};
};

/// Fixed-capacity inline-storage wrapper around SpscByteRing (zero heap).
template <uint32_t kCapacity>
class StaticSpscByteRing : public SpscByteRing {
  static_assert(kCapacity >= 2u && kCapacity <= SpscByteRing::kMaxCapacity &&
                    (kCapacity & (kCapacity - 1u)) == 0u,
                "StaticSpscByteRing capacity must be a power of 2 in [2, 2^30]");

 public:
  StaticSpscByteRing() noexcept : SpscByteRing(buf_, kCapacity) {}

 private:
  uint8_t buf_[kCapacity]{};
};

}  // namespace umx
