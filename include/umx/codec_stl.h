/**
 * @file codec_stl.h
 * Tier 2: Opt-in header-only ZERO-MACRO automatic serialization for C++ STL
 * containers and C++17 aggregate structs over UMX ZeroCopyRing / umx_link.
 *
 * Core `libumx.a` NEVER includes this header, keeping MCU/RTOS core builds
 * 100% free of STL containers and heap dependencies.
 *
 * Zero-macro guarantee:
 *   - No UMX_FIELDS(...) or UMX_SERIALIZABLE(...) macros are required.
 *   - On C++17+, any plain aggregate `struct` containing scalars, C arrays,
 *     `std::string`, `std::vector`, `std::array`, `std::optional`, `std::pair`,
 *     `std::tuple`, `std::map`, `std::unordered_map`, `std::set`, or nested
 *     aggregate structs (up to 64 direct fields) is automatically serialized
 *     in compact little-endian binary format with a compile-time recursive
 *     structural `TypeHash` and zero-trust wire bounds validation.
 *   - Any struct or container transitively containing a raw pointer (`T*`),
 *     function pointer (`void(*)()`), member pointer, `std::function`,
 *     `std::shared_ptr`, `std::unique_ptr`, or non-aggregate handle is rejected
 *     at compile time (`umx::IsSerializable<T>::value == false`) and steered
 *     to process-local `<umx/local_channel.h>`.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include <array>
#include <map>
#include <set>
#include <string>
#include <tuple>
#include <type_traits>
#include <unordered_map>
#include <utility>
#include <vector>

#if __cplusplus >= 201703L && defined(__has_include)
#if __has_include(<optional>)
#include <optional>
#define UMX_HAS_STD_OPTIONAL 1
#endif
#endif

#include <umx/node.h>
#include <umx/topic.h>
#include <umx/type_traits.h>

namespace umx {

namespace detail {

// ============================================================================
// Wire Buffer Cursor Helpers (Explicit Little-Endian, Zero-Trust Bounds Check)
// ============================================================================

struct WireWriter {
  uint8_t *dst;
  size_t cap;
  size_t pos{0u};

  bool WriteBytes(const void *src, size_t n) noexcept {
    if (n > cap - pos) return false;
    if (n > 0u) {
      ::memcpy(dst + pos, src, n);
      pos += n;
    }
    return true;
  }

  bool WriteU8(uint8_t v) noexcept { return WriteBytes(&v, 1u); }

  bool WriteU16LE(uint16_t v) noexcept {
    uint8_t b[2] = {static_cast<uint8_t>(v & 0xFFu),
                    static_cast<uint8_t>((v >> 8u) & 0xFFu)};
    return WriteBytes(b, 2u);
  }

  bool WriteU32LE(uint32_t v) noexcept {
    uint8_t b[4] = {static_cast<uint8_t>(v & 0xFFu),
                    static_cast<uint8_t>((v >> 8u) & 0xFFu),
                    static_cast<uint8_t>((v >> 16u) & 0xFFu),
                    static_cast<uint8_t>((v >> 24u) & 0xFFu)};
    return WriteBytes(b, 4u);
  }

  bool WriteU64LE(uint64_t v) noexcept {
    uint8_t b[8];
    for (size_t i = 0u; i < 8u; ++i) {
      b[i] = static_cast<uint8_t>((v >> (i * 8u)) & 0xFFu);
    }
    return WriteBytes(b, 8u);
  }
};

struct WireReader {
  const uint8_t *src;
  size_t len;
  size_t pos{0u};

  size_t Remaining() const noexcept { return len - pos; }

  bool ReadBytes(void *dst, size_t n) noexcept {
    if (n > Remaining()) return false;
    if (n > 0u) {
      ::memcpy(dst, src + pos, n);
      pos += n;
    }
    return true;
  }

  bool ReadU8(uint8_t *out) noexcept { return ReadBytes(out, 1u); }

  bool ReadU16LE(uint16_t *out) noexcept {
    uint8_t b[2];
    if (!ReadBytes(b, 2u)) return false;
    *out = static_cast<uint16_t>(static_cast<uint16_t>(b[0]) |
                                 (static_cast<uint16_t>(b[1]) << 8u));
    return true;
  }

  bool ReadU32LE(uint32_t *out) noexcept {
    uint8_t b[4];
    if (!ReadBytes(b, 4u)) return false;
    *out = static_cast<uint32_t>(b[0]) | (static_cast<uint32_t>(b[1]) << 8u) |
           (static_cast<uint32_t>(b[2]) << 16u) |
           (static_cast<uint32_t>(b[3]) << 24u);
    return true;
  }

  bool ReadU64LE(uint64_t *out) noexcept {
    uint8_t b[8];
    if (!ReadBytes(b, 8u)) return false;
    uint64_t v = 0u;
    for (size_t i = 0u; i < 8u; ++i) {
      v |= static_cast<uint64_t>(b[i]) << (i * 8u);
    }
    *out = v;
    return true;
  }
};

// ============================================================================
// Recursive StlCodecImpl<T> (Zero-Macro, Strict DAG Type Classification)
// ============================================================================

template <typename T, typename Enable = void>
struct StlCodecImpl {
  static constexpr bool kSupported = false;
};

template <typename T>
struct StlCodecSupported {
  static constexpr bool value = StlCodecImpl<RemoveCvRefT<T>>::kSupported;
};

// --- 1. Wire-Safe Scalars & Enums (bool, integers, floats, enums) ---

template <typename T>
struct StlCodecImpl<
    T, typename std::enable_if<IsWireSafeScalar<T>::value>::type> {
  static constexpr bool kSupported = true;

  static constexpr uint32_t StructuralHash(uint32_t h) noexcept {
    h = Fnv1aMixByte(h, std::is_floating_point<T>::value
                            ? 0x11u
                            : (std::is_enum<T>::value
                                   ? 0x12u
                                   : (std::is_signed<T>::value ? 0x13u : 0x14u)));
    return Fnv1aMixU32(h, static_cast<uint32_t>(sizeof(T)));
  }

  static size_t EncodedSize(const T &) noexcept { return sizeof(T); }

  static bool Encode(const T &v, WireWriter &w) noexcept {
    return EncodeScalar<T>(v, w);
  }

  static bool Decode(WireReader &r, T *out) noexcept {
    return DecodeScalar<T>(r, out);
  }

 private:
  template <typename U,
            typename std::enable_if<std::is_same<U, bool>::value, int>::type = 0>
  static bool EncodeScalar(const U &v, WireWriter &w) noexcept {
    return w.WriteU8(v ? 1u : 0u);
  }

  template <typename U,
            typename std::enable_if<std::is_same<U, bool>::value, int>::type = 0>
  static bool DecodeScalar(WireReader &r, U *out) noexcept {
    uint8_t b = 0u;
    if (!r.ReadU8(&b) || b > 1u) return false;
    *out = (b != 0u);
    return true;
  }

  template <typename U,
            typename std::enable_if<!std::is_same<U, bool>::value &&
                                        sizeof(U) == 1u,
                                    int>::type = 0>
  static bool EncodeScalar(const U &v, WireWriter &w) noexcept {
    uint8_t raw = 0u;
    ::memcpy(&raw, &v, 1u);
    return w.WriteU8(raw);
  }

  template <typename U,
            typename std::enable_if<!std::is_same<U, bool>::value &&
                                        sizeof(U) == 1u,
                                    int>::type = 0>
  static bool DecodeScalar(WireReader &r, U *out) noexcept {
    uint8_t raw = 0u;
    if (!r.ReadU8(&raw)) return false;
    ::memcpy(out, &raw, 1u);
    return true;
  }

  template <typename U, typename std::enable_if<sizeof(U) == 2u, int>::type = 0>
  static bool EncodeScalar(const U &v, WireWriter &w) noexcept {
    uint16_t raw = 0u;
    ::memcpy(&raw, &v, 2u);
    return w.WriteU16LE(raw);
  }

  template <typename U, typename std::enable_if<sizeof(U) == 2u, int>::type = 0>
  static bool DecodeScalar(WireReader &r, U *out) noexcept {
    uint16_t raw = 0u;
    if (!r.ReadU16LE(&raw)) return false;
    ::memcpy(out, &raw, 2u);
    return true;
  }

  template <typename U, typename std::enable_if<sizeof(U) == 4u, int>::type = 0>
  static bool EncodeScalar(const U &v, WireWriter &w) noexcept {
    uint32_t raw = 0u;
    ::memcpy(&raw, &v, 4u);
    return w.WriteU32LE(raw);
  }

  template <typename U, typename std::enable_if<sizeof(U) == 4u, int>::type = 0>
  static bool DecodeScalar(WireReader &r, U *out) noexcept {
    uint32_t raw = 0u;
    if (!r.ReadU32LE(&raw)) return false;
    ::memcpy(out, &raw, 4u);
    return true;
  }

  template <typename U, typename std::enable_if<sizeof(U) == 8u, int>::type = 0>
  static bool EncodeScalar(const U &v, WireWriter &w) noexcept {
    uint64_t raw = 0u;
    ::memcpy(&raw, &v, 8u);
    return w.WriteU64LE(raw);
  }

  template <typename U, typename std::enable_if<sizeof(U) == 8u, int>::type = 0>
  static bool DecodeScalar(WireReader &r, U *out) noexcept {
    uint64_t raw = 0u;
    if (!r.ReadU64LE(&raw)) return false;
    ::memcpy(out, &raw, 8u);
    return true;
  }
};

// --- 2. C Arrays T[N] ---

template <typename Elem, size_t N>
struct StlCodecImpl<
    Elem[N], typename std::enable_if<StlCodecSupported<Elem>::value>::type> {
  static constexpr bool kSupported = true;

  static constexpr uint32_t StructuralHash(uint32_t h) noexcept {
    h = Fnv1aMixByte(h, 0x20u);
    h = Fnv1aMixU32(h, static_cast<uint32_t>(N));
    return StlCodecImpl<RemoveCvRefT<Elem>>::StructuralHash(h);
  }

  static size_t EncodedSize(const Elem (&arr)[N]) noexcept {
    size_t total = 0u;
    for (size_t i = 0u; i < N; ++i) {
      total += StlCodecImpl<RemoveCvRefT<Elem>>::EncodedSize(arr[i]);
    }
    return total;
  }

  static bool Encode(const Elem (&arr)[N], WireWriter &w) noexcept {
    for (size_t i = 0u; i < N; ++i) {
      if (!StlCodecImpl<RemoveCvRefT<Elem>>::Encode(arr[i], w)) return false;
    }
    return true;
  }

  static bool Decode(WireReader &r, Elem (*out)[N]) noexcept {
    for (size_t i = 0u; i < N; ++i) {
      if (!StlCodecImpl<RemoveCvRefT<Elem>>::Decode(r, &((*out)[i]))) {
        return false;
      }
    }
    return true;
  }
};

// --- 3. std::string ---

template <>
struct StlCodecImpl<std::string, void> {
  static constexpr bool kSupported = true;

  static constexpr uint32_t StructuralHash(uint32_t h) noexcept {
    return Fnv1aMixByte(h, 0x30u);
  }

  static size_t EncodedSize(const std::string &s) noexcept {
    return sizeof(uint32_t) + s.size();
  }

  static bool Encode(const std::string &s, WireWriter &w) noexcept {
    if (s.size() > UINT32_MAX) return false;
    if (!w.WriteU32LE(static_cast<uint32_t>(s.size()))) return false;
    return w.WriteBytes(s.data(), s.size());
  }

  static bool Decode(WireReader &r, std::string *out) noexcept {
    uint32_t n = 0u;
    if (!r.ReadU32LE(&n)) return false;
    if (n > r.Remaining()) return false;  // Zero-trust OOM guard!
    out->resize(n);
    if (n > 0u) {
      if (!r.ReadBytes(&((*out)[0]), n)) return false;
    }
    return true;
  }
};

// --- 4. std::vector<T> ---

template <typename Elem>
struct StlCodecImpl<
    std::vector<Elem>,
    typename std::enable_if<StlCodecSupported<Elem>::value>::type> {
  static constexpr bool kSupported = true;

  static constexpr uint32_t StructuralHash(uint32_t h) noexcept {
    h = Fnv1aMixByte(h, 0x31u);
    return StlCodecImpl<RemoveCvRefT<Elem>>::StructuralHash(h);
  }

  static size_t EncodedSize(const std::vector<Elem> &v) noexcept {
    size_t total = sizeof(uint32_t);
    if (IsWireSafeScalar<Elem>::value) {
      return total + v.size() * sizeof(Elem);
    }
    for (size_t i = 0u; i < v.size(); ++i) {
      total += StlCodecImpl<RemoveCvRefT<Elem>>::EncodedSize(v[i]);
    }
    return total;
  }

  static bool Encode(const std::vector<Elem> &v, WireWriter &w) noexcept {
    if (v.size() > UINT32_MAX) return false;
    if (!w.WriteU32LE(static_cast<uint32_t>(v.size()))) return false;
    return EncodeElements<Elem>(v, w);
  }

  static bool Decode(WireReader &r, std::vector<Elem> *out) noexcept {
    uint32_t n = 0u;
    if (!r.ReadU32LE(&n)) return false;
    // Every encoded element occupies at least 1 byte on the wire!
    if (n > r.Remaining()) return false;
    return DecodeElements<Elem>(r, n, out);
  }

 private:
  template <typename U,
            typename std::enable_if<std::is_same<U, uint8_t>::value ||
                                        std::is_same<U, int8_t>::value ||
                                        std::is_same<U, char>::value,
                                    int>::type = 0>
  static bool EncodeElements(const std::vector<U> &v, WireWriter &w) noexcept {
    return v.empty() || w.WriteBytes(v.data(), v.size());
  }

  template <typename U,
            typename std::enable_if<!(std::is_same<U, uint8_t>::value ||
                                      std::is_same<U, int8_t>::value ||
                                      std::is_same<U, char>::value),
                                    int>::type = 0>
  static bool EncodeElements(const std::vector<U> &v, WireWriter &w) noexcept {
    for (size_t i = 0u; i < v.size(); ++i) {
      if (!StlCodecImpl<RemoveCvRefT<U>>::Encode(v[i], w)) return false;
    }
    return true;
  }

  template <typename U,
            typename std::enable_if<std::is_same<U, uint8_t>::value ||
                                        std::is_same<U, int8_t>::value ||
                                        std::is_same<U, char>::value,
                                    int>::type = 0>
  static bool DecodeElements(WireReader &r, uint32_t n,
                             std::vector<U> *out) noexcept {
    out->resize(n);
    return n == 0u || r.ReadBytes(out->data(), n);
  }

  template <typename U,
            typename std::enable_if<!(std::is_same<U, uint8_t>::value ||
                                      std::is_same<U, int8_t>::value ||
                                      std::is_same<U, char>::value),
                                    int>::type = 0>
  static bool DecodeElements(WireReader &r, uint32_t n,
                             std::vector<U> *out) noexcept {
    out->clear();
    out->resize(n);
    for (uint32_t i = 0u; i < n; ++i) {
      if (!StlCodecImpl<RemoveCvRefT<U>>::Decode(r, &((*out)[i]))) {
        out->clear();
        return false;
      }
    }
    return true;
  }
};

// --- 5. std::array<T, N> ---

template <typename Elem, size_t N>
struct StlCodecImpl<
    std::array<Elem, N>,
    typename std::enable_if<StlCodecSupported<Elem>::value>::type> {
  static constexpr bool kSupported = true;

  static constexpr uint32_t StructuralHash(uint32_t h) noexcept {
    h = Fnv1aMixByte(h, 0x32u);
    h = Fnv1aMixU32(h, static_cast<uint32_t>(N));
    return StlCodecImpl<RemoveCvRefT<Elem>>::StructuralHash(h);
  }

  static size_t EncodedSize(const std::array<Elem, N> &a) noexcept {
    size_t total = 0u;
    for (size_t i = 0u; i < N; ++i) {
      total += StlCodecImpl<RemoveCvRefT<Elem>>::EncodedSize(a[i]);
    }
    return total;
  }

  static bool Encode(const std::array<Elem, N> &a, WireWriter &w) noexcept {
    for (size_t i = 0u; i < N; ++i) {
      if (!StlCodecImpl<RemoveCvRefT<Elem>>::Encode(a[i], w)) return false;
    }
    return true;
  }

  static bool Decode(WireReader &r, std::array<Elem, N> *out) noexcept {
    for (size_t i = 0u; i < N; ++i) {
      if (!StlCodecImpl<RemoveCvRefT<Elem>>::Decode(r, &((*out)[i]))) {
        return false;
      }
    }
    return true;
  }
};

// --- 6. std::pair<A, B> ---

template <typename A, typename B>
struct StlCodecImpl<
    std::pair<A, B>,
    typename std::enable_if<StlCodecSupported<A>::value &&
                            StlCodecSupported<B>::value>::type> {
  static constexpr bool kSupported = true;

  static constexpr uint32_t StructuralHash(uint32_t h) noexcept {
    h = Fnv1aMixByte(h, 0x33u);
    h = StlCodecImpl<RemoveCvRefT<A>>::StructuralHash(h);
    return StlCodecImpl<RemoveCvRefT<B>>::StructuralHash(h);
  }

  static size_t EncodedSize(const std::pair<A, B> &p) noexcept {
    return StlCodecImpl<RemoveCvRefT<A>>::EncodedSize(p.first) +
           StlCodecImpl<RemoveCvRefT<B>>::EncodedSize(p.second);
  }

  static bool Encode(const std::pair<A, B> &p, WireWriter &w) noexcept {
    return StlCodecImpl<RemoveCvRefT<A>>::Encode(p.first, w) &&
           StlCodecImpl<RemoveCvRefT<B>>::Encode(p.second, w);
  }

  static bool Decode(WireReader &r, std::pair<A, B> *out) noexcept {
    return StlCodecImpl<RemoveCvRefT<A>>::Decode(r, &out->first) &&
           StlCodecImpl<RemoveCvRefT<B>>::Decode(r, &out->second);
  }
};

// --- 7. std::tuple<Ts...> ---

template <typename... Ts>
struct AllStlSupported;

template <>
struct AllStlSupported<> : std::true_type {};

template <typename Head, typename... Tail>
struct AllStlSupported<Head, Tail...>
    : std::integral_constant<bool, StlCodecSupported<Head>::value &&
                                       AllStlSupported<Tail...>::value> {};

template <typename Tuple, size_t I, size_t N>
struct TupleCodecHelper {
  using Elem = RemoveCvRefT<typename std::tuple_element<I, Tuple>::type>;

  static constexpr uint32_t Hash(uint32_t h) noexcept {
    return TupleCodecHelper<Tuple, I + 1u, N>::Hash(
        StlCodecImpl<Elem>::StructuralHash(h));
  }

  static size_t Size(const Tuple &t) noexcept {
    return StlCodecImpl<Elem>::EncodedSize(std::get<I>(t)) +
           TupleCodecHelper<Tuple, I + 1u, N>::Size(t);
  }

  static bool Encode(const Tuple &t, WireWriter &w) noexcept {
    return StlCodecImpl<Elem>::Encode(std::get<I>(t), w) &&
           TupleCodecHelper<Tuple, I + 1u, N>::Encode(t, w);
  }

  static bool Decode(WireReader &r, Tuple *out) noexcept {
    return StlCodecImpl<Elem>::Decode(r, &std::get<I>(*out)) &&
           TupleCodecHelper<Tuple, I + 1u, N>::Decode(r, out);
  }
};

template <typename Tuple, size_t N>
struct TupleCodecHelper<Tuple, N, N> {
  static constexpr uint32_t Hash(uint32_t h) noexcept { return h; }
  static size_t Size(const Tuple &) noexcept { return 0u; }
  static bool Encode(const Tuple &, WireWriter &) noexcept { return true; }
  static bool Decode(WireReader &, Tuple *) noexcept { return true; }
};

template <typename... Ts>
struct StlCodecImpl<
    std::tuple<Ts...>,
    typename std::enable_if<AllStlSupported<Ts...>::value>::type> {
  static constexpr bool kSupported = true;
  using Helper = TupleCodecHelper<std::tuple<Ts...>, 0u, sizeof...(Ts)>;

  static constexpr uint32_t StructuralHash(uint32_t h) noexcept {
    h = Fnv1aMixByte(h, 0x34u);
    h = Fnv1aMixU32(h, static_cast<uint32_t>(sizeof...(Ts)));
    return Helper::Hash(h);
  }

  static size_t EncodedSize(const std::tuple<Ts...> &t) noexcept {
    return Helper::Size(t);
  }

  static bool Encode(const std::tuple<Ts...> &t, WireWriter &w) noexcept {
    return Helper::Encode(t, w);
  }

  static bool Decode(WireReader &r, std::tuple<Ts...> *out) noexcept {
    return Helper::Decode(r, out);
  }
};

// --- 8. Associative Containers: std::map, std::unordered_map, std::set ---

template <typename K, typename V>
struct StlCodecImpl<
    std::map<K, V>,
    typename std::enable_if<StlCodecSupported<K>::value &&
                            StlCodecSupported<V>::value>::type> {
  static constexpr bool kSupported = true;

  static constexpr uint32_t StructuralHash(uint32_t h) noexcept {
    h = Fnv1aMixByte(h, 0x35u);
    h = StlCodecImpl<RemoveCvRefT<K>>::StructuralHash(h);
    return StlCodecImpl<RemoveCvRefT<V>>::StructuralHash(h);
  }

  static size_t EncodedSize(const std::map<K, V> &m) noexcept {
    size_t total = sizeof(uint32_t);
    for (typename std::map<K, V>::const_iterator it = m.begin(); it != m.end();
         ++it) {
      total += StlCodecImpl<RemoveCvRefT<K>>::EncodedSize(it->first);
      total += StlCodecImpl<RemoveCvRefT<V>>::EncodedSize(it->second);
    }
    return total;
  }

  static bool Encode(const std::map<K, V> &m, WireWriter &w) noexcept {
    if (m.size() > UINT32_MAX) return false;
    if (!w.WriteU32LE(static_cast<uint32_t>(m.size()))) return false;
    for (typename std::map<K, V>::const_iterator it = m.begin(); it != m.end();
         ++it) {
      if (!StlCodecImpl<RemoveCvRefT<K>>::Encode(it->first, w) ||
          !StlCodecImpl<RemoveCvRefT<V>>::Encode(it->second, w)) {
        return false;
      }
    }
    return true;
  }

  static bool Decode(WireReader &r, std::map<K, V> *out) noexcept {
    uint32_t n = 0u;
    if (!r.ReadU32LE(&n) || n > r.Remaining()) return false;
    out->clear();
    for (uint32_t i = 0u; i < n; ++i) {
      K k{};
      V v{};
      if (!StlCodecImpl<RemoveCvRefT<K>>::Decode(r, &k) ||
          !StlCodecImpl<RemoveCvRefT<V>>::Decode(r, &v)) {
        out->clear();
        return false;
      }
      (*out)[std::move(k)] = std::move(v);
    }
    return true;
  }
};

template <typename K, typename V>
struct StlCodecImpl<
    std::unordered_map<K, V>,
    typename std::enable_if<StlCodecSupported<K>::value &&
                            StlCodecSupported<V>::value>::type> {
  static constexpr bool kSupported = true;

  static constexpr uint32_t StructuralHash(uint32_t h) noexcept {
    h = Fnv1aMixByte(h, 0x36u);
    h = StlCodecImpl<RemoveCvRefT<K>>::StructuralHash(h);
    return StlCodecImpl<RemoveCvRefT<V>>::StructuralHash(h);
  }

  static size_t EncodedSize(const std::unordered_map<K, V> &m) noexcept {
    size_t total = sizeof(uint32_t);
    for (typename std::unordered_map<K, V>::const_iterator it = m.begin();
         it != m.end(); ++it) {
      total += StlCodecImpl<RemoveCvRefT<K>>::EncodedSize(it->first);
      total += StlCodecImpl<RemoveCvRefT<V>>::EncodedSize(it->second);
    }
    return total;
  }

  static bool Encode(const std::unordered_map<K, V> &m, WireWriter &w) noexcept {
    if (m.size() > UINT32_MAX) return false;
    if (!w.WriteU32LE(static_cast<uint32_t>(m.size()))) return false;
    for (typename std::unordered_map<K, V>::const_iterator it = m.begin();
         it != m.end(); ++it) {
      if (!StlCodecImpl<RemoveCvRefT<K>>::Encode(it->first, w) ||
          !StlCodecImpl<RemoveCvRefT<V>>::Encode(it->second, w)) {
        return false;
      }
    }
    return true;
  }

  static bool Decode(WireReader &r, std::unordered_map<K, V> *out) noexcept {
    uint32_t n = 0u;
    if (!r.ReadU32LE(&n) || n > r.Remaining()) return false;
    out->clear();
    for (uint32_t i = 0u; i < n; ++i) {
      K k{};
      V v{};
      if (!StlCodecImpl<RemoveCvRefT<K>>::Decode(r, &k) ||
          !StlCodecImpl<RemoveCvRefT<V>>::Decode(r, &v)) {
        out->clear();
        return false;
      }
      (*out)[std::move(k)] = std::move(v);
    }
    return true;
  }
};

template <typename Elem>
struct StlCodecImpl<
    std::set<Elem>,
    typename std::enable_if<StlCodecSupported<Elem>::value>::type> {
  static constexpr bool kSupported = true;

  static constexpr uint32_t StructuralHash(uint32_t h) noexcept {
    h = Fnv1aMixByte(h, 0x37u);
    return StlCodecImpl<RemoveCvRefT<Elem>>::StructuralHash(h);
  }

  static size_t EncodedSize(const std::set<Elem> &s) noexcept {
    size_t total = sizeof(uint32_t);
    for (typename std::set<Elem>::const_iterator it = s.begin(); it != s.end();
         ++it) {
      total += StlCodecImpl<RemoveCvRefT<Elem>>::EncodedSize(*it);
    }
    return total;
  }

  static bool Encode(const std::set<Elem> &s, WireWriter &w) noexcept {
    if (s.size() > UINT32_MAX) return false;
    if (!w.WriteU32LE(static_cast<uint32_t>(s.size()))) return false;
    for (typename std::set<Elem>::const_iterator it = s.begin(); it != s.end();
         ++it) {
      if (!StlCodecImpl<RemoveCvRefT<Elem>>::Encode(*it, w)) return false;
    }
    return true;
  }

  static bool Decode(WireReader &r, std::set<Elem> *out) noexcept {
    uint32_t n = 0u;
    if (!r.ReadU32LE(&n) || n > r.Remaining()) return false;
    out->clear();
    for (uint32_t i = 0u; i < n; ++i) {
      Elem v{};
      if (!StlCodecImpl<RemoveCvRefT<Elem>>::Decode(r, &v)) {
        out->clear();
        return false;
      }
      out->insert(std::move(v));
    }
    return true;
  }
};

#if defined(UMX_HAS_STD_OPTIONAL)
// --- 9. std::optional<T> (C++17) ---

template <typename Elem>
struct StlCodecImpl<
    std::optional<Elem>,
    typename std::enable_if<StlCodecSupported<Elem>::value>::type> {
  static constexpr bool kSupported = true;

  static constexpr uint32_t StructuralHash(uint32_t h) noexcept {
    h = Fnv1aMixByte(h, 0x38u);
    return StlCodecImpl<RemoveCvRefT<Elem>>::StructuralHash(h);
  }

  static size_t EncodedSize(const std::optional<Elem> &opt) noexcept {
    return 1u + (opt.has_value()
                     ? StlCodecImpl<RemoveCvRefT<Elem>>::EncodedSize(*opt)
                     : 0u);
  }

  static bool Encode(const std::optional<Elem> &opt, WireWriter &w) noexcept {
    if (!w.WriteU8(opt.has_value() ? 1u : 0u)) return false;
    if (opt.has_value()) {
      return StlCodecImpl<RemoveCvRefT<Elem>>::Encode(*opt, w);
    }
    return true;
  }

  static bool Decode(WireReader &r, std::optional<Elem> *out) noexcept {
    uint8_t present = 0u;
    if (!r.ReadU8(&present) || present > 1u) return false;
    if (present == 0u) {
      out->reset();
      return true;
    }
    Elem v{};
    if (!StlCodecImpl<RemoveCvRefT<Elem>>::Decode(r, &v)) {
      out->reset();
      return false;
    }
    *out = std::move(v);
    return true;
  }
};
#endif

#if __cplusplus >= 201703L
// --- 10. C++17 Zero-Macro Aggregate Structs (Up to 64 Fields, Nested!) ---

template <typename T>
struct AggregateHashConstexpr {
  template <typename... Fields>
  static constexpr uint32_t HashTypes(uint32_t h) noexcept {
    h = Fnv1aMixByte(h, 0x40u);
    h = Fnv1aMixU32(h, static_cast<uint32_t>(sizeof...(Fields)));
    ((h = StlCodecImpl<RemoveCvRefT<Fields>>::StructuralHash(h)), ...);
    return h;
  }

  struct TypeCollector {
    template <typename... Fields>
    constexpr std::integral_constant<uint32_t, HashTypes<Fields...>(2166136261u)>
    operator()(Fields &&...) const noexcept {
      return {};
    }
  };

  static constexpr uint32_t kSubHash =
      decltype(ApplyToAggregateFields(std::declval<T &>(),
                                      TypeCollector{}))::value;
};

template <typename T>
struct StlCodecImpl<
    T, typename std::enable_if<
           IsReflectableAggregate<T>::value && !IsWireSafeScalar<T>::value &&
           AllAggregateFieldsSatisfy<T, StlCodecSupported>::value>::type> {
  static constexpr bool kSupported = true;

  static constexpr uint32_t StructuralHash(uint32_t h) noexcept {
    return Fnv1aMixU32(h, AggregateHashConstexpr<T>::kSubHash);
  }

  static size_t EncodedSize(const T &obj) noexcept {
    return ApplyToAggregateFields(obj, [](const auto &...fields) -> size_t {
      return (size_t{0u} + ... +
              StlCodecImpl<RemoveCvRefT<decltype(fields)>>::EncodedSize(fields));
    });
  }

  static bool Encode(const T &obj, WireWriter &w) noexcept {
    return ApplyToAggregateFields(obj, [&w](const auto &...fields) -> bool {
      return (StlCodecImpl<RemoveCvRefT<decltype(fields)>>::Encode(fields, w) &&
              ...);
    });
  }

  static bool Decode(WireReader &r, T *out) noexcept {
    return ApplyToAggregateFields(*out, [&r](auto &...fields) -> bool {
      return (StlCodecImpl<RemoveCvRefT<decltype(fields)>>::Decode(r, &fields) &&
              ...);
    });
  }
};
#endif  // __cplusplus >= 201703L

}  // namespace detail

// ============================================================================
// Automatic Codec<T> Specialization (Plugs Directly Into BytesPublisher/Sub)
// ============================================================================

template <typename T>
struct Codec<
    T, typename std::enable_if<detail::StlCodecSupported<T>::value>::type> {
  static constexpr Encoding kEncoding = Encoding::kUmxPod;

  static constexpr uint32_t ComputeTypeHash() noexcept {
    const uint32_t h = detail::StlCodecImpl<detail::RemoveCvRefT<T>>::
        StructuralHash(2166136261u);
    return h == 0u ? 1u : h;
  }

  static constexpr uint32_t kTypeHash = ComputeTypeHash();

  static size_t MaxEncodedSize(const T &msg) noexcept {
    return detail::StlCodecImpl<detail::RemoveCvRefT<T>>::EncodedSize(msg);
  }

  static bool Encode(const T &msg, void *dst, size_t cap,
                     uint32_t *out_len) noexcept {
    if (!out_len || (cap > 0u && !dst)) return false;
    detail::WireWriter w{static_cast<uint8_t *>(dst), cap, 0u};
    if (!detail::StlCodecImpl<detail::RemoveCvRefT<T>>::Encode(msg, w)) {
      return false;
    }
    if (w.pos > UINT32_MAX) return false;
    *out_len = static_cast<uint32_t>(w.pos);
    return true;
  }

  static bool Decode(const void *src, size_t len, T *out_msg) noexcept {
    if (!out_msg || (len > 0u && !src)) return false;
    detail::WireReader r{static_cast<const uint8_t *>(src), len, 0u};
    if (!detail::StlCodecImpl<detail::RemoveCvRefT<T>>::Decode(r, out_msg)) {
      return false;
    }
    // Reject trailing garbage bytes for strict wire contract integrity.
    return r.Remaining() == 0u;
  }
};

// ============================================================================
// Ergonomic Typed EncodedTopic<T>, EncodedPublisher<T>, EncodedSubscriber<T>
// ============================================================================

template <typename T>
struct EncodedTopic {
  static_assert(
      IsSerializable<T>::value,
      "umx::EncodedTopic<T> requires a serializable type T (no raw pointers, "
      "function pointers, std::function, or handles; use umx::ObjectRing<T> / "
      "LocalTopic<T> for process-local non-serializable objects)");

  using MessageType = T;

  const char *path;
  BytesTopicQos qos;
  uint32_t type_hash;

  constexpr explicit EncodedTopic(const char *p,
                                  BytesTopicQos q = DefaultQos(),
                                  uint32_t hash = Codec<T>::kTypeHash) noexcept
      : path(p), qos(q), type_hash(hash) {}

  static constexpr BytesTopicQos DefaultQos() noexcept {
    BytesTopicQos q{};
    q.encoding = Codec<T>::kEncoding;
    return q;
  }
};

template <typename T>
class EncodedPublisher {
 public:
  static_assert(
      IsSerializable<T>::value,
      "umx::EncodedPublisher<T> requires a serializable type T (use "
      "umx::ObjectRing<T> for non-serializable types)");

  EncodedPublisher() noexcept = default;
  explicit EncodedPublisher(BytesPublisher &&pub) noexcept
      : pub_(std::move(pub)) {}

  bool valid() const noexcept { return pub_.valid(); }
  explicit operator bool() const noexcept { return valid(); }
  umx_err error() const noexcept { return pub_.error(); }
  void Close() noexcept { pub_.Close(); }

  umx_err Publish(const T &msg, uint64_t stamp_ns = 0u,
                  uint16_t flags = 0u) noexcept {
    return pub_.PublishEncoded<T>(msg, stamp_ns, flags);
  }

  uint32_t SubscriberCount() const noexcept { return pub_.SubscriberCount(); }

 private:
  BytesPublisher pub_{};
};

template <typename T>
class EncodedSubscriber {
 public:
  static_assert(
      IsSerializable<T>::value,
      "umx::EncodedSubscriber<T> requires a serializable type T (use "
      "umx::ObjectRing<T> for non-serializable types)");

  EncodedSubscriber() noexcept = default;
  explicit EncodedSubscriber(BytesSubscriber &&sub) noexcept
      : sub_(std::move(sub)) {}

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

  umx_err TryTake(T *out_msg, SampleMeta *meta_out = nullptr) noexcept {
    return sub_.TryTakeDecoded<T>(out_msg, meta_out);
  }

  umx_err Take(T *out_msg, int64_t timeout_ns = -1,
               SampleMeta *meta_out = nullptr,
               const std::atomic<bool> *cancel = nullptr) noexcept {
    if (!out_msg) return UMX_ERR_INVALID;
    const bool infinite = (timeout_ns < 0);
    const uint64_t deadline =
        (timeout_ns > 0)
            ? (pal::MonotonicTimeNs() + static_cast<uint64_t>(timeout_ns))
            : 0u;
    for (;;) {
      const umx_err rc = TryTake(out_msg, meta_out);
      if (rc != UMX_ERR_EMPTY) return rc;
      if (timeout_ns == 0) return UMX_ERR_TIMEOUT;
      int64_t rem = -1;
      if (!infinite) {
        const uint64_t now = pal::MonotonicTimeNs();
        if (now >= deadline) return UMX_ERR_TIMEOUT;
        rem = static_cast<int64_t>(deadline - now);
      }
      const umx_err wrc = WaitForData(rem, cancel);
      if (wrc != UMX_OK) return wrc;
    }
  }

  WaitChannelItem MakeWaitItem() const noexcept { return sub_.MakeWaitItem(); }

 private:
  BytesSubscriber sub_{};
};

template <typename T>
inline EncodedPublisher<T> AdvertiseEncoded(Node &node,
                                            const EncodedTopic<T> &topic) noexcept {
  return EncodedPublisher<T>(
      node.AdvertiseBytes(topic.path, topic.qos, topic.type_hash));
}

template <typename T>
inline EncodedPublisher<T> AdvertiseEncoded(
    Node &node, const char *path,
    BytesTopicQos qos = EncodedTopic<T>::DefaultQos()) noexcept {
  qos.encoding = Codec<T>::kEncoding;
  return EncodedPublisher<T>(
      node.AdvertiseBytes(path, qos, Codec<T>::kTypeHash));
}

template <typename T>
inline EncodedSubscriber<T> SubscribeEncoded(
    Node &node, const EncodedTopic<T> &topic,
    const SubscribeOptions &opts = SubscribeOptions{}) noexcept {
  return EncodedSubscriber<T>(
      node.SubscribeBytes(topic.path, topic.qos, topic.type_hash, opts));
}

template <typename T>
inline EncodedSubscriber<T> SubscribeEncoded(
    Node &node, const char *path,
    BytesTopicQos qos = EncodedTopic<T>::DefaultQos(),
    const SubscribeOptions &opts = SubscribeOptions{}) noexcept {
  qos.encoding = Codec<T>::kEncoding;
  return EncodedSubscriber<T>(
      node.SubscribeBytes(path, qos, Codec<T>::kTypeHash, opts));
}

}  // namespace umx
