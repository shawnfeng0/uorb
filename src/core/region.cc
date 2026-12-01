#include <umx/region.h>

#include <string.h>

namespace umx {

namespace {

bool IsAllowedTopicSegmentChar(char c) noexcept {
  return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
         (c >= '0' && c <= '9') || c == '_' || c == '-' || c == '.' || c == '@';
}

bool IsAllowedDomainChar(char c) noexcept {
  return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
         (c >= '0' && c <= '9') || c == '_' || c == '-';
}

constexpr char kShmSuffix[] = ".shm";
constexpr size_t kShmSuffixLen = sizeof(kShmSuffix) - 1;

}  // namespace

bool ValidateTopicName(const char *topic) noexcept {
  if (!topic || topic[0] != '/') {
    return false;
  }
  size_t len = 0;
  size_t seg_len = 0;
  size_t seg_dots = 0;

  for (size_t i = 1; topic[i] != '\0'; ++i) {
    ++len;
    if (len >= kMaxTopicLength) {
      return false;
    }
    const char c = topic[i];
    if (c == '/') {
      // Reject empty segment ("//") and "." or ".." segments.
      if (seg_len == 0 || (seg_dots == seg_len && seg_len <= 2)) {
        return false;
      }
      seg_len = 0;
      seg_dots = 0;
      continue;
    }
    if (!IsAllowedTopicSegmentChar(c)) {
      return false;
    }
    ++seg_len;
    if (c == '.') {
      ++seg_dots;
    }
  }

  // Must have at least 1 non-empty trailing segment and not end with "." or "..".
  if (seg_len == 0 || (seg_dots == seg_len && seg_len <= 2)) {
    return false;
  }
  return true;
}

bool ValidateDomainName(const char *domain) noexcept {
  if (!domain || domain[0] == '\0') {
    return false;
  }
  size_t len = 0;
  for (size_t i = 0; domain[i] != '\0'; ++i) {
    if (!IsAllowedDomainChar(domain[i])) {
      return false;
    }
    ++len;
    if (len > kMaxDomainLength) {
      return false;
    }
  }
  return true;
}

bool EncodeTopicFilename(const char *topic, char *out_buf,
                         size_t out_cap) noexcept {
  if (!out_buf || !ValidateTopicName(topic)) {
    return false;
  }
  const size_t body_len = ::strlen(topic + 1);
  if (body_len + kShmSuffixLen + 1 > out_cap) {
    return false;
  }
  for (size_t i = 0; i < body_len; ++i) {
    const char c = topic[1 + i];
    out_buf[i] = (c == '/') ? '~' : c;
  }
  ::memcpy(out_buf + body_len, kShmSuffix, kShmSuffixLen + 1);
  return true;
}

bool DecodeTopicFilename(const char *filename, char *out_topic,
                         size_t out_cap) noexcept {
  if (!filename || !out_topic) {
    return false;
  }
  const size_t len = ::strlen(filename);
  if (len <= kShmSuffixLen) {
    return false;
  }
  const size_t body_len = len - kShmSuffixLen;
  if (::memcmp(filename + body_len, kShmSuffix, kShmSuffixLen) != 0) {
    return false;
  }
  if (1 + body_len + 1 > out_cap) {
    return false;
  }
  out_topic[0] = '/';
  for (size_t i = 0; i < body_len; ++i) {
    const char c = filename[i];
    if (c == '/') {
      return false;  // encoded filename must be flat
    }
    out_topic[1 + i] = (c == '~') ? '/' : c;
  }
  out_topic[1 + body_len] = '\0';
  return ValidateTopicName(out_topic);
}

// ============================================================================
// StaticRegion
// ============================================================================

umx_err StaticRegion::Attach(void *buffer, size_t size,
                             size_t required_alignment,
                             bool zero_init) noexcept {
  if (!buffer || size == 0 || required_alignment == 0 ||
      (required_alignment & (required_alignment - 1)) != 0) {
    return UMX_ERR_INVALID;
  }
  if ((reinterpret_cast<uintptr_t>(buffer) & (required_alignment - 1)) != 0) {
    return UMX_ERR_INVALID;
  }
  if (zero_init) {
    ::memset(buffer, 0, size);
  }
  data_ = static_cast<uint8_t *>(buffer);
  size_ = size;
  return UMX_OK;
}

// ============================================================================
// HeapRegion
// ============================================================================

umx_err HeapRegion::Allocate(size_t size, size_t alignment) noexcept {
  if (size == 0 || alignment == 0 || (alignment & (alignment - 1)) != 0) {
    return UMX_ERR_INVALID;
  }
  Close();
  void *mem = pal::AllocAligned(size, alignment);
  if (!mem) {
    return UMX_ERR_NO_MEM;
  }
  ::memset(mem, 0, size);
  data_ = static_cast<uint8_t *>(mem);
  size_ = size;
  return UMX_OK;
}

void HeapRegion::Close() noexcept {
  if (data_) {
    pal::FreeAligned(data_);
    data_ = nullptr;
    size_ = 0;
  }
}

#if !defined(UMX_ENABLE_SHM) || !UMX_ENABLE_SHM

// Stub implementation when SHM is disabled at compile time (RTOS/MCU builds).
ShmRegion::ShmRegion(ShmRegion &&other) noexcept
    : data_(other.data_), size_(other.size_), fd_(other.fd_) {
  ::memcpy(path_, other.path_, sizeof(path_));
  other.data_ = nullptr;
  other.size_ = 0;
  other.fd_ = -1;
  other.path_[0] = '\0';
}

ShmRegion &ShmRegion::operator=(ShmRegion &&other) noexcept {
  if (this != &other) {
    data_ = other.data_;
    size_ = other.size_;
    fd_ = other.fd_;
    ::memcpy(path_, other.path_, sizeof(path_));
    other.data_ = nullptr;
    other.size_ = 0;
    other.fd_ = -1;
    other.path_[0] = '\0';
  }
  return *this;
}

umx_err ShmRegion::ResolveDomainDir(const ShmOpenOptions &, char *,
                                    size_t) noexcept {
  return UMX_ERR_UNSUPPORTED;
}

umx_err ShmRegion::ResolveTopicPath(const char *, const ShmOpenOptions &,
                                    char *, size_t) noexcept {
  return UMX_ERR_UNSUPPORTED;
}

umx_err ShmRegion::OpenOrCreate(const char *, size_t, const ShmOpenOptions &,
                                ShmInitFn, ShmVerifyFn, void *,
                                ShmOpenOutcome *) noexcept {
  return UMX_ERR_UNSUPPORTED;
}

umx_err ShmRegion::OpenExisting(const char *, const ShmOpenOptions &,
                                ShmVerifyFn, void *, bool) noexcept {
  return UMX_ERR_UNSUPPORTED;
}

void ShmRegion::Close() noexcept {
  data_ = nullptr;
  size_ = 0;
  fd_ = -1;
  path_[0] = '\0';
}

umx_err ShmRegion::UnlinkTopic(const char *, const ShmOpenOptions &) noexcept {
  return UMX_ERR_UNSUPPORTED;
}

#endif  // !UMX_ENABLE_SHM

}  // namespace umx
