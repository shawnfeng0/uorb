#include <umx/node.h>

#include <new>
#include <stdlib.h>
#include <string.h>

#if UMX_ENABLE_SHM
#include <dirent.h>
#endif

namespace umx {

namespace detail {

struct ChannelBacking {
  std::atomic<uint32_t> refcount{1u};
  bool in_process_registry{false};
  bool is_shm{false};
  bool is_static{false};
  ChannelMode mode{ChannelMode::kInline};
  char domain[kMaxDomainLength + 1u]{};
  char topic[kMaxTopicLength + 1u]{};

  StaticRegion static_reg{};
  HeapRegion heap_reg{};
#if UMX_ENABLE_SHM
  ShmRegion shm_reg{};
#endif

  InlineRing inline_ring{};
  ZeroCopyRing zc_ring{};
  FramePool frame_pool{};

  ChannelBacking *next{nullptr};

  RegionView region_view() const noexcept {
#if UMX_ENABLE_SHM
    if (is_shm) return shm_reg.view();
#endif
    if (is_static) return static_reg.view();
    return heap_reg.view();
  }
};

namespace {

struct ProcessRegistry {
  std::atomic<uint32_t> init_state{0u};
  alignas(pal::Mutex) uint8_t mu_raw[sizeof(pal::Mutex)];
  ChannelBacking *head{nullptr};

  pal::Mutex &Mu() noexcept {
    if (UMX_LIKELY(init_state.load(std::memory_order_acquire) == 2u)) {
      return *reinterpret_cast<pal::Mutex *>(mu_raw);
    }
    uint32_t expected = 0u;
    if (init_state.compare_exchange_strong(expected, 1u,
                                           std::memory_order_acq_rel,
                                           std::memory_order_acquire)) {
      ::new (mu_raw) pal::Mutex();
      head = nullptr;
      init_state.store(2u, std::memory_order_release);
      return *reinterpret_cast<pal::Mutex *>(mu_raw);
    }
    while (init_state.load(std::memory_order_acquire) != 2u) {
      pal::CpuRelax();
    }
    return *reinterpret_cast<pal::Mutex *>(mu_raw);
  }

  ChannelBacking *FindLocked(const char *domain,
                             const char *topic) const noexcept {
    for (ChannelBacking *cur = head; cur != nullptr; cur = cur->next) {
      if (::strcmp(cur->domain, domain) == 0 &&
          ::strcmp(cur->topic, topic) == 0) {
        return cur;
      }
    }
    return nullptr;
  }

  void InsertLocked(ChannelBacking *b) noexcept {
    b->in_process_registry = true;
    b->next = head;
    head = b;
  }

  void UnlinkLocked(ChannelBacking *b) noexcept {
    ChannelBacking **pp = &head;
    while (*pp != nullptr) {
      if (*pp == b) {
        *pp = b->next;
        b->next = nullptr;
        b->in_process_registry = false;
        return;
      }
      pp = &((*pp)->next);
    }
  }
};

ProcessRegistry g_proc_reg;

}  // namespace

void RetainBacking(ChannelBacking *b) noexcept {
  if (b) {
    b->refcount.fetch_add(1u, std::memory_order_acq_rel);
  }
}

void ReleaseBacking(ChannelBacking *b) noexcept {
  if (!b) return;
  if (!b->in_process_registry) {
    if (b->refcount.fetch_sub(1u, std::memory_order_acq_rel) == 1u) {
      pal::Delete(b);
    }
    return;
  }

  // Fast path: decrement without locking while refcount > 1.
  uint32_t cur = b->refcount.load(std::memory_order_acquire);
  while (cur > 1u) {
    if (b->refcount.compare_exchange_weak(cur, cur - 1u,
                                          std::memory_order_acq_rel,
                                          std::memory_order_acquire)) {
      return;
    }
  }

  // Final 1 -> 0 transition happens under registry mutex so concurrent lookups
  // can never observe or resurrect a dying entry.
  bool should_delete = false;
  {
    pal::LockGuard<pal::Mutex> lk(g_proc_reg.Mu());
    if (b->refcount.fetch_sub(1u, std::memory_order_acq_rel) == 1u) {
      g_proc_reg.UnlinkLocked(b);
      should_delete = true;
    }
  }
  if (should_delete) {
    pal::Delete(b);
  }
}

InlineRing BackingInlineRing(ChannelBacking *b) noexcept {
  return b ? b->inline_ring : InlineRing{};
}

ZeroCopyRing BackingZeroCopyRing(ChannelBacking *b) noexcept {
  return b ? b->zc_ring : ZeroCopyRing{};
}

FramePool BackingFramePool(ChannelBacking *b) noexcept {
  return b ? b->frame_pool : FramePool{};
}

ChannelMode BackingMode(const ChannelBacking *b) noexcept {
  return b ? b->mode : ChannelMode::kInline;
}

const ChannelContractHeader *BackingContract(const ChannelBacking *b) noexcept {
  if (!b) return nullptr;
  if (b->mode == ChannelMode::kInline) return b->inline_ring.contract();
  if (b->mode == ChannelMode::kFramePool) return b->frame_pool.contract();
  return b->zc_ring.contract();
}

}  // namespace detail

namespace {

bool UseShmForScope(Scope scope) noexcept {
#if UMX_ENABLE_SHM
  return scope != Scope::kProcess;
#else
  (void)scope;
  return false;
#endif
}

bool MatchesTopicPrefix(const char *topic, const char *prefix) noexcept {
  if (!topic) return false;
  if (!prefix || prefix[0] == '\0' ||
      (prefix[0] == '/' && prefix[1] == '\0')) {
    return true;
  }
  const size_t plen = ::strlen(prefix);
  if (::strncmp(topic, prefix, plen) != 0) {
    return false;
  }
  if (prefix[plen - 1u] == '/') {
    return true;
  }
  return topic[plen] == '\0' || topic[plen] == '/';
}

void FillTopicInfoFromHeaders(const char *topic,
                              const ChannelContractHeader *c,
                              const ChannelHotHeader *h, bool is_shm,
                              TopicInfo *out) noexcept {
  *out = TopicInfo{};
  const size_t tlen = ::strlen(topic);
  const size_t copy_len = tlen > kMaxTopicLength ? kMaxTopicLength : tlen;
  ::memcpy(out->topic, topic, copy_len);
  out->topic[copy_len] = '\0';
  out->mode = static_cast<ChannelMode>(c->channel_mode);
  out->scope = static_cast<Scope>(c->scope);
  out->encoding = static_cast<Encoding>(c->encoding);
  out->overflow = static_cast<OverflowPolicy>(c->overflow_policy);
  out->durability = static_cast<Durability>(c->durability);
  out->retention = static_cast<RetentionPolicy>(c->retention_policy);
  out->type_hash = c->type_hash;
  out->payload_size = c->payload_size;
  out->queue_depth = c->queue_depth;
  out->active_pubs = h->active_pubs.load(std::memory_order_acquire);
  out->active_subs = h->active_subs.load(std::memory_order_acquire);
  out->is_shm = is_shm;
}

#if UMX_ENABLE_SHM
umx_err InitShmInlineCb(void *addr, size_t size, bool was_abandoned,
                        void *ctx) noexcept {
  const auto *cfg = static_cast<const InlineRingConfig *>(ctx);
  InlineRing r;
  return r.Init(RegionView{static_cast<uint8_t *>(addr), size}, *cfg,
                was_abandoned);
}

umx_err VerifyShmInlineCb(const void *addr, size_t size, void *ctx) noexcept {
  const auto *cfg = static_cast<const InlineRingConfig *>(ctx);
  InlineRing r;
  return r.Attach(
      RegionView{const_cast<uint8_t *>(static_cast<const uint8_t *>(addr)),
                 size},
      *cfg);
}

umx_err InitShmZcCb(void *addr, size_t size, bool was_abandoned,
                    void *ctx) noexcept {
  const auto *cfg = static_cast<const ZeroCopyRingConfig *>(ctx);
  ZeroCopyRing r;
  return r.Init(RegionView{static_cast<uint8_t *>(addr), size}, *cfg,
                was_abandoned);
}

umx_err VerifyShmZcCb(const void *addr, size_t size, void *ctx) noexcept {
  const auto *cfg = static_cast<const ZeroCopyRingConfig *>(ctx);
  ZeroCopyRing r;
  return r.Attach(
      RegionView{const_cast<uint8_t *>(static_cast<const uint8_t *>(addr)),
                 size},
      *cfg);
}

umx_err InitShmFramePoolCb(void *addr, size_t size, bool was_abandoned,
                           void *ctx) noexcept {
  const auto *cfg = static_cast<const FramePoolConfig *>(ctx);
  FramePool p;
  return p.Init(RegionView{static_cast<uint8_t *>(addr), size}, *cfg,
                was_abandoned);
}

umx_err VerifyShmFramePoolCb(const void *addr, size_t size, void *ctx) noexcept {
  const auto *cfg = static_cast<const FramePoolConfig *>(ctx);
  FramePool p;
  return p.Attach(
      RegionView{const_cast<uint8_t *>(static_cast<const uint8_t *>(addr)),
                 size},
      *cfg);
}

umx_err VerifyAnyExistingHeaderCb(const void *addr, size_t size,
                                  void * /*ctx*/) noexcept {
  if (!addr || size < sizeof(ChannelContractHeader) + sizeof(ChannelHotHeader)) {
    return UMX_ERR_CORRUPTED;
  }
  const auto *c = static_cast<const ChannelContractHeader *>(addr);
  const auto *h = reinterpret_cast<const ChannelHotHeader *>(
      static_cast<const uint8_t *>(addr) + sizeof(ChannelContractHeader));
  if (h->ready_flag.load(std::memory_order_acquire) != 1u ||
      c->magic != kChannelMagic) {
    return UMX_ERR_CORRUPTED;
  }
  if (c->protocol_version != kChannelProtocolVersion) {
    return UMX_ERR_VERSION_MISMATCH;
  }
  return UMX_OK;
}
#endif

}  // namespace

// ============================================================================
// BytesLoan / BytesView / BytesPublisher / BytesSubscriber
// ============================================================================

BytesLoan::BytesLoan(detail::ChannelBacking *b, ZeroCopyLoan &&l) noexcept
    : backing_(b), loan_(static_cast<ZeroCopyLoan &&>(l)), err_(UMX_OK) {
  detail::RetainBacking(backing_);
}

BytesLoan::BytesLoan(BytesLoan &&other) noexcept
    : backing_(other.backing_),
      loan_(static_cast<ZeroCopyLoan &&>(other.loan_)),
      err_(other.err_) {
  other.backing_ = nullptr;
  other.err_ = UMX_ERR_INVALID;
}

BytesLoan &BytesLoan::operator=(BytesLoan &&other) noexcept {
  if (this != &other) {
    Discard();
    backing_ = other.backing_;
    loan_ = static_cast<ZeroCopyLoan &&>(other.loan_);
    err_ = other.err_;
    other.backing_ = nullptr;
    other.err_ = UMX_ERR_INVALID;
  }
  return *this;
}

umx_err BytesLoan::Send(uint32_t actual_len, uint64_t stamp_ns,
                        uint16_t flags) noexcept {
  if (!valid()) return err_ != UMX_OK ? err_ : UMX_ERR_INVALID;
  const umx_err rc = loan_.Send(actual_len, stamp_ns, flags);
  detail::ReleaseBacking(backing_);
  backing_ = nullptr;
  err_ = UMX_ERR_INVALID;
  return rc;
}

void BytesLoan::Discard() noexcept {
  loan_.Discard();
  if (backing_) {
    detail::ReleaseBacking(backing_);
    backing_ = nullptr;
  }
}

BytesView::BytesView(detail::ChannelBacking *b, SampleView &&v) noexcept
    : backing_(b), view_(static_cast<SampleView &&>(v)) {
  detail::RetainBacking(backing_);
}

BytesView::BytesView(BytesView &&other) noexcept
    : backing_(other.backing_), view_(static_cast<SampleView &&>(other.view_)) {
  other.backing_ = nullptr;
}

BytesView &BytesView::operator=(BytesView &&other) noexcept {
  if (this != &other) {
    Release();
    backing_ = other.backing_;
    view_ = static_cast<SampleView &&>(other.view_);
    other.backing_ = nullptr;
  }
  return *this;
}

void BytesView::Release() noexcept {
  view_.Release();
  if (backing_) {
    detail::ReleaseBacking(backing_);
    backing_ = nullptr;
  }
}

BytesPublisher::BytesPublisher(detail::ChannelBacking *b,
                               ZeroCopyWriter &&w) noexcept
    : backing_(b), writer_(static_cast<ZeroCopyWriter &&>(w)), err_(UMX_OK) {}

BytesPublisher::BytesPublisher(BytesPublisher &&other) noexcept
    : backing_(other.backing_),
      writer_(static_cast<ZeroCopyWriter &&>(other.writer_)),
      err_(other.err_) {
  other.backing_ = nullptr;
  other.err_ = UMX_ERR_INVALID;
}

BytesPublisher &BytesPublisher::operator=(BytesPublisher &&other) noexcept {
  if (this != &other) {
    Close();
    backing_ = other.backing_;
    writer_ = static_cast<ZeroCopyWriter &&>(other.writer_);
    err_ = other.err_;
    other.backing_ = nullptr;
    other.err_ = UMX_ERR_INVALID;
  }
  return *this;
}

void BytesPublisher::Close() noexcept {
  writer_.Close();
  if (backing_) {
    detail::ReleaseBacking(backing_);
    backing_ = nullptr;
  }
}

BytesLoan BytesPublisher::LoanBytes(uint32_t size) noexcept {
  if (!valid()) return BytesLoan(err_ != UMX_OK ? err_ : UMX_ERR_INVALID);
  ZeroCopyLoan raw_loan;
  const umx_err rc = writer_.LoanBytes(size, &raw_loan);
  if (rc != UMX_OK) return BytesLoan(rc);
  return BytesLoan(backing_, static_cast<ZeroCopyLoan &&>(raw_loan));
}

umx_err BytesPublisher::Publish(const void *data, uint32_t size,
                                uint64_t stamp_ns, uint16_t flags) noexcept {
  if (!valid()) return err_ != UMX_OK ? err_ : UMX_ERR_INVALID;
  return writer_.Publish(data, size, stamp_ns, flags);
}

BytesSubscriber::BytesSubscriber(detail::ChannelBacking *b,
                                 ZeroCopyReader &&r) noexcept
    : backing_(b), reader_(static_cast<ZeroCopyReader &&>(r)), err_(UMX_OK) {}

BytesSubscriber::BytesSubscriber(BytesSubscriber &&other) noexcept
    : backing_(other.backing_),
      reader_(static_cast<ZeroCopyReader &&>(other.reader_)),
      max_age_ns_(other.max_age_ns_),
      expired_count_(other.expired_count_),
      err_(other.err_) {
  other.backing_ = nullptr;
  other.max_age_ns_ = 0u;
  other.expired_count_ = 0u;
  other.err_ = UMX_ERR_INVALID;
}

BytesSubscriber &BytesSubscriber::operator=(BytesSubscriber &&other) noexcept {
  if (this != &other) {
    Close();
    backing_ = other.backing_;
    reader_ = static_cast<ZeroCopyReader &&>(other.reader_);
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

void BytesSubscriber::Close() noexcept {
  reader_.Close();
  if (backing_) {
    detail::ReleaseBacking(backing_);
    backing_ = nullptr;
  }
}

umx_err BytesSubscriber::WaitForData(
    int64_t timeout_ns, const std::atomic<bool> *cancel) const noexcept {
  if (!valid()) return err_ != UMX_OK ? err_ : UMX_ERR_INVALID;
  return reader_.WaitForData(timeout_ns, cancel);
}

umx_err BytesSubscriber::TryTakeView(BytesView *out_view) noexcept {
  if (!valid() || !out_view) return UMX_ERR_INVALID;
  out_view->Release();
  for (;;) {
    SampleView raw_view;
    const umx_err rc = reader_.TryTakeView(&raw_view);
    if (rc != UMX_OK) return rc;
    if (max_age_ns_ > 0u) {
      const uint64_t now = pal::MonotonicTimeNs();
      const uint64_t pub_ns = raw_view.meta().published_ns;
      if (now > pub_ns && (now - pub_ns) > max_age_ns_) {
        raw_view.Release();
        ++expired_count_;
        continue;
      }
    }
    *out_view = BytesView(backing_, static_cast<SampleView &&>(raw_view));
    return UMX_OK;
  }
}

umx_err BytesSubscriber::TakeView(BytesView *out_view, int64_t timeout_ns,
                                  const std::atomic<bool> *cancel) noexcept {
  if (!valid() || !out_view) return UMX_ERR_INVALID;
  const bool infinite = (timeout_ns < 0);
  const uint64_t deadline =
      (timeout_ns > 0)
          ? (pal::MonotonicTimeNs() + static_cast<uint64_t>(timeout_ns))
          : 0u;
  for (;;) {
    const umx_err rc = TryTakeView(out_view);
    if (rc != UMX_ERR_EMPTY) {
      return rc;
    }
    if (timeout_ns == 0) {
      return UMX_ERR_TIMEOUT;
    }
    int64_t rem = -1;
    if (!infinite) {
      const uint64_t now = pal::MonotonicTimeNs();
      if (now >= deadline) return UMX_ERR_TIMEOUT;
      rem = static_cast<int64_t>(deadline - now);
    }
    const umx_err wrc = reader_.WaitForData(rem, cancel);
    if (wrc != UMX_OK) return wrc;
  }
}

// ============================================================================
// RawPublisher / RawSubscriber
// ============================================================================

RawPublisher::RawPublisher(detail::ChannelBacking *b,
                           InlineWriter &&iw) noexcept
    : backing_(b),
      mode_(ChannelMode::kInline),
      inline_writer_(static_cast<InlineWriter &&>(iw)),
      err_(UMX_OK) {}

RawPublisher::RawPublisher(detail::ChannelBacking *b,
                           ZeroCopyWriter &&zw) noexcept
    : backing_(b),
      mode_(ChannelMode::kZeroCopy),
      zc_writer_(static_cast<ZeroCopyWriter &&>(zw)),
      err_(UMX_OK) {}

RawPublisher::RawPublisher(RawPublisher &&other) noexcept
    : backing_(other.backing_),
      mode_(other.mode_),
      inline_writer_(static_cast<InlineWriter &&>(other.inline_writer_)),
      zc_writer_(static_cast<ZeroCopyWriter &&>(other.zc_writer_)),
      err_(other.err_) {
  other.backing_ = nullptr;
  other.err_ = UMX_ERR_INVALID;
}

RawPublisher &RawPublisher::operator=(RawPublisher &&other) noexcept {
  if (this != &other) {
    Close();
    backing_ = other.backing_;
    mode_ = other.mode_;
    inline_writer_ = static_cast<InlineWriter &&>(other.inline_writer_);
    zc_writer_ = static_cast<ZeroCopyWriter &&>(other.zc_writer_);
    err_ = other.err_;
    other.backing_ = nullptr;
    other.err_ = UMX_ERR_INVALID;
  }
  return *this;
}

void RawPublisher::Close() noexcept {
  inline_writer_.Close();
  zc_writer_.Close();
  if (backing_) {
    detail::ReleaseBacking(backing_);
    backing_ = nullptr;
  }
}

ChannelMode RawPublisher::mode() const noexcept { return mode_; }

const ChannelContractHeader *RawPublisher::contract() const noexcept {
  return detail::BackingContract(backing_);
}

umx_err RawPublisher::Publish(const void *data, uint32_t len, uint64_t stamp_ns,
                              uint16_t flags) noexcept {
  if (!valid()) return err_ != UMX_OK ? err_ : UMX_ERR_INVALID;
  if (mode_ == ChannelMode::kInline) {
    const ChannelContractHeader *c = contract();
    if (!c || len != c->payload_size || !data) {
      return UMX_ERR_INVALID;
    }
    return inline_writer_.Publish(data, stamp_ns, flags);
  }
  return zc_writer_.Publish(data, len, stamp_ns, flags);
}

uint32_t RawPublisher::SubscriberCount() const noexcept {
  if (!valid()) return 0u;
  return (mode_ == ChannelMode::kInline) ? inline_writer_.SubscriberCount()
                                         : zc_writer_.SubscriberCount();
}

RawSubscriber::RawSubscriber(detail::ChannelBacking *b,
                             InlineReader &&ir) noexcept
    : backing_(b),
      mode_(ChannelMode::kInline),
      inline_reader_(static_cast<InlineReader &&>(ir)),
      err_(UMX_OK) {}

RawSubscriber::RawSubscriber(detail::ChannelBacking *b,
                             ZeroCopyReader &&zr) noexcept
    : backing_(b),
      mode_(ChannelMode::kZeroCopy),
      zc_reader_(static_cast<ZeroCopyReader &&>(zr)),
      err_(UMX_OK) {}

RawSubscriber::RawSubscriber(RawSubscriber &&other) noexcept
    : backing_(other.backing_),
      mode_(other.mode_),
      inline_reader_(static_cast<InlineReader &&>(other.inline_reader_)),
      zc_reader_(static_cast<ZeroCopyReader &&>(other.zc_reader_)),
      max_age_ns_(other.max_age_ns_),
      expired_count_(other.expired_count_),
      err_(other.err_) {
  other.backing_ = nullptr;
  other.max_age_ns_ = 0u;
  other.expired_count_ = 0u;
  other.err_ = UMX_ERR_INVALID;
}

RawSubscriber &RawSubscriber::operator=(RawSubscriber &&other) noexcept {
  if (this != &other) {
    Close();
    backing_ = other.backing_;
    mode_ = other.mode_;
    inline_reader_ = static_cast<InlineReader &&>(other.inline_reader_);
    zc_reader_ = static_cast<ZeroCopyReader &&>(other.zc_reader_);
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

void RawSubscriber::Close() noexcept {
  inline_reader_.Close();
  zc_reader_.Close();
  if (backing_) {
    detail::ReleaseBacking(backing_);
    backing_ = nullptr;
  }
}

ChannelMode RawSubscriber::mode() const noexcept { return mode_; }

const ChannelContractHeader *RawSubscriber::contract() const noexcept {
  return detail::BackingContract(backing_);
}

TopicInfo RawSubscriber::Info() const noexcept {
  TopicInfo info{};
  if (!valid()) return info;
  const ChannelContractHeader *c = contract();
  const ChannelHotHeader *h =
      (mode_ == ChannelMode::kInline) ? backing_->inline_ring.hot()
                                      : backing_->zc_ring.hot();
  if (c && h) {
    FillTopicInfoFromHeaders(backing_->topic, c, h, backing_->is_shm, &info);
  }
  return info;
}

bool RawSubscriber::HasData() const noexcept {
  if (!valid()) return false;
  return (mode_ == ChannelMode::kInline) ? inline_reader_.HasData()
                                         : zc_reader_.HasData();
}

umx_err RawSubscriber::WaitForData(
    int64_t timeout_ns, const std::atomic<bool> *cancel) const noexcept {
  if (!valid()) return err_ != UMX_OK ? err_ : UMX_ERR_INVALID;
  return (mode_ == ChannelMode::kInline)
             ? inline_reader_.WaitForData(timeout_ns, cancel)
             : zc_reader_.WaitForData(timeout_ns, cancel);
}

umx_err RawSubscriber::TryTake(void *dst, uint32_t max_len,
                               SampleMeta *meta_out) noexcept {
  if (!valid() || (max_len > 0u && !dst)) return UMX_ERR_INVALID;
  if (mode_ == ChannelMode::kInline) {
    const ChannelContractHeader *c = contract();
    if (!c) return UMX_ERR_INVALID;
    if (max_len < c->payload_size) {
      if (!inline_reader_.HasData()) return UMX_ERR_EMPTY;
      if (meta_out) {
        *meta_out = SampleMeta{};
        meta_out->payload_len = c->payload_size;
      }
      return UMX_ERR_NO_MEM;
    }
    for (;;) {
      SampleMeta m{};
      const umx_err rc = inline_reader_.TryTake(dst, &m);
      if (rc != UMX_OK) return rc;
      if (max_age_ns_ > 0u) {
        const uint64_t now = pal::MonotonicTimeNs();
        if (now > m.published_ns && (now - m.published_ns) > max_age_ns_) {
          ++expired_count_;
          continue;
        }
      }
      if (meta_out) *meta_out = m;
      return UMX_OK;
    }
  }

  for (;;) {
    SampleView view;
    const umx_err rc = zc_reader_.TryTakeView(&view);
    if (rc != UMX_OK) return rc;
    if (max_age_ns_ > 0u) {
      const uint64_t now = pal::MonotonicTimeNs();
      const uint64_t pub_ns = view.meta().published_ns;
      if (now > pub_ns && (now - pub_ns) > max_age_ns_) {
        view.Release();
        ++expired_count_;
        continue;
      }
    }
    if (meta_out) {
      *meta_out = view.meta();
    }
    if (view.size() > max_len) {
      return UMX_ERR_NO_MEM;
    }
    if (view.size() > 0u) {
      ::memcpy(dst, view.bytes(), view.size());
    }
    return UMX_OK;
  }
}

umx_err RawSubscriber::TryTakeView(BytesView *out_view) noexcept {
  if (!valid() || !out_view) return UMX_ERR_INVALID;
  if (mode_ != ChannelMode::kZeroCopy) return UMX_ERR_UNSUPPORTED;
  out_view->Release();
  for (;;) {
    SampleView raw_view;
    const umx_err rc = zc_reader_.TryTakeView(&raw_view);
    if (rc != UMX_OK) return rc;
    if (max_age_ns_ > 0u) {
      const uint64_t now = pal::MonotonicTimeNs();
      const uint64_t pub_ns = raw_view.meta().published_ns;
      if (now > pub_ns && (now - pub_ns) > max_age_ns_) {
        raw_view.Release();
        ++expired_count_;
        continue;
      }
    }
    *out_view = BytesView(backing_, static_cast<SampleView &&>(raw_view));
    return UMX_OK;
  }
}

umx_err RawSubscriber::Take(void *dst, uint32_t max_len, int64_t timeout_ns,
                            SampleMeta *meta_out,
                            const std::atomic<bool> *cancel) noexcept {
  if (!valid()) return err_ != UMX_OK ? err_ : UMX_ERR_INVALID;
  const bool infinite = (timeout_ns < 0);
  const uint64_t deadline =
      (timeout_ns > 0)
          ? (pal::MonotonicTimeNs() + static_cast<uint64_t>(timeout_ns))
          : 0u;
  for (;;) {
    const umx_err rc = TryTake(dst, max_len, meta_out);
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

uint64_t RawSubscriber::dropped_count() const noexcept {
  if (!valid()) return 0u;
  return (mode_ == ChannelMode::kInline) ? inline_reader_.dropped_count()
                                         : zc_reader_.dropped_count();
}

WaitChannelItem RawSubscriber::MakeWaitItem() const noexcept {
  if (!valid()) return WaitChannelItem{};
  return (mode_ == ChannelMode::kInline) ? inline_reader_.MakeWaitItem()
                                         : zc_reader_.MakeWaitItem();
}

// ============================================================================
// Node
// ============================================================================

struct Node::PinnedListNode {
  detail::ChannelBacking *backing{nullptr};
  PinnedListNode *next{nullptr};
};

Node::Node(const NodeOptions &opts) noexcept
    : source_id_(opts.source_id), shm_file_mode_(opts.shm_file_mode) {
  const char *dom = opts.domain;
#if UMX_ENABLE_SHM
  if (!dom || dom[0] == '\0') {
    dom = ::getenv("UMX_DOMAIN");
  }
#endif
  if (!dom || dom[0] == '\0') {
    dom = "default";
  }
  if (!ValidateDomainName(dom)) {
    err_ = UMX_ERR_INVALID;
    return;
  }
  const size_t dlen = ::strlen(dom);
  ::memcpy(domain_, dom, dlen + 1u);

#if UMX_ENABLE_SHM
  if (opts.shm_dir && opts.shm_dir[0] != '\0') {
    const size_t slen = ::strlen(opts.shm_dir);
    if (slen >= sizeof(shm_dir_)) {
      err_ = UMX_ERR_INVALID;
      return;
    }
    ::memcpy(shm_dir_, opts.shm_dir, slen + 1u);
  }
#endif
  err_ = UMX_OK;
}

Node::~Node() noexcept {
  PinnedListNode *cur = nullptr;
  {
    pal::LockGuard<pal::Mutex> lk(detail::g_proc_reg.Mu());
    cur = pinned_head_;
    pinned_head_ = nullptr;
  }
  while (cur != nullptr) {
    PinnedListNode *nxt = cur->next;
    detail::ReleaseBacking(cur->backing);
    pal::Delete(cur);
    cur = nxt;
  }
}

Node::Node(Node &&other) noexcept
    : source_id_(other.source_id_),
      shm_file_mode_(other.shm_file_mode_),
      pinned_head_(other.pinned_head_),
      err_(other.err_) {
  ::memcpy(domain_, other.domain_, sizeof(domain_));
#if UMX_ENABLE_SHM
  ::memcpy(shm_dir_, other.shm_dir_, sizeof(shm_dir_));
#endif
  other.pinned_head_ = nullptr;
  other.err_ = UMX_ERR_INVALID;
}

Node &Node::operator=(Node &&other) noexcept {
  if (this != &other) {
    PinnedListNode *cur = nullptr;
    {
      pal::LockGuard<pal::Mutex> lk(detail::g_proc_reg.Mu());
      cur = pinned_head_;
      pinned_head_ = other.pinned_head_;
      other.pinned_head_ = nullptr;
    }
    while (cur != nullptr) {
      PinnedListNode *nxt = cur->next;
      detail::ReleaseBacking(cur->backing);
      pal::Delete(cur);
      cur = nxt;
    }
    ::memcpy(domain_, other.domain_, sizeof(domain_));
#if UMX_ENABLE_SHM
    ::memcpy(shm_dir_, other.shm_dir_, sizeof(shm_dir_));
#endif
    source_id_ = other.source_id_;
    shm_file_mode_ = other.shm_file_mode_;
    err_ = other.err_;
    other.err_ = UMX_ERR_INVALID;
  }
  return *this;
}

ShmOpenOptions Node::MakeShmOptions() const noexcept {
  ShmOpenOptions opts{};
#if UMX_ENABLE_SHM
  opts.base_dir = (shm_dir_[0] != '\0') ? shm_dir_ : nullptr;
#else
  opts.base_dir = nullptr;
#endif
  opts.domain = domain_;
  opts.file_mode = shm_file_mode_;
  opts.recreate_if_abandoned_size_mismatch = true;
  return opts;
}

void Node::TrackPinnedBacking(detail::ChannelBacking *b) noexcept {
  if (!b) return;
  for (PinnedListNode *cur = pinned_head_; cur != nullptr; cur = cur->next) {
    if (cur->backing == b) {
      return;
    }
  }
  auto *node = pal::New<PinnedListNode>();
  if (!node) return;
  detail::RetainBacking(b);
  node->backing = b;
  node->next = pinned_head_;
  pinned_head_ = node;
}

umx_err Node::OpenOrCreateInlineBacking(const char *path,
                                        const InlineRingConfig &cfg,
                                        detail::ChannelBacking **out) noexcept {
  *out = nullptr;
  if (!valid()) return err_;
  if (!ValidateTopicName(path)) return UMX_ERR_INVALID;

  // 1. Check intra-process registry first (covers Scope::kProcess, MCU builds,
  //    and pre-registered StaticRegion buffers).
  {
    pal::LockGuard<pal::Mutex> lk(detail::g_proc_reg.Mu());
    detail::ChannelBacking *existing =
        detail::g_proc_reg.FindLocked(domain_, path);
    if (existing) {
      if (existing->mode != ChannelMode::kInline) {
        return UMX_ERR_QOS_MISMATCH;
      }
      InlineRing verify_ring;
      const umx_err vrc = verify_ring.Attach(existing->region_view(), cfg);
      if (vrc != UMX_OK) return vrc;
      detail::RetainBacking(existing);
      *out = existing;
      return UMX_OK;
    }

    if (!UseShmForScope(cfg.scope)) {
      InlineRingConfig eff = cfg;
      if (eff.scope != Scope::kExportable) eff.scope = Scope::kProcess;
      const size_t req = InlineRing::RequiredBytes(eff);
      if (req == 0u) return UMX_ERR_INVALID;

      auto *b = pal::New<detail::ChannelBacking>();
      if (!b) return UMX_ERR_NO_MEM;
      const umx_err arc = b->heap_reg.Allocate(req, 64u);
      if (arc != UMX_OK) {
        pal::Delete(b);
        return arc;
      }
      const umx_err irc = b->inline_ring.Init(b->heap_reg.view(), eff);
      if (irc != UMX_OK) {
        pal::Delete(b);
        return irc;
      }
      b->mode = ChannelMode::kInline;
      b->is_shm = false;
      ::memcpy(b->domain, domain_, sizeof(b->domain));
      const size_t plen = ::strlen(path);
      ::memcpy(b->topic, path, plen + 1u);
      detail::g_proc_reg.InsertLocked(b);
      *out = b;
      // Pin intra-process backing to Node lifetime (survives pub close -> sub join).
      TrackPinnedBacking(b);
      return UMX_OK;
    }
  }

#if UMX_ENABLE_SHM
  const size_t req = InlineRing::RequiredBytes(cfg);
  if (req == 0u) return UMX_ERR_INVALID;

  auto *b = pal::New<detail::ChannelBacking>();
  if (!b) return UMX_ERR_NO_MEM;

  InlineRingConfig mut_cfg = cfg;
  const umx_err orc = b->shm_reg.OpenOrCreate(
      path, req, MakeShmOptions(), &InitShmInlineCb, &VerifyShmInlineCb,
      &mut_cfg);
  if (orc != UMX_OK) {
    pal::Delete(b);
    return orc;
  }
  const umx_err arc = b->inline_ring.Attach(b->shm_reg.view(), cfg);
  if (arc != UMX_OK) {
    pal::Delete(b);
    return arc;
  }
  b->mode = ChannelMode::kInline;
  b->is_shm = true;
  ::memcpy(b->domain, domain_, sizeof(b->domain));
  const size_t plen = ::strlen(path);
  ::memcpy(b->topic, path, plen + 1u);
  *out = b;
  return UMX_OK;
#else
  return UMX_ERR_UNSUPPORTED;
#endif
}

umx_err Node::OpenOrCreateZeroCopyBacking(
    const char *path, const ZeroCopyRingConfig &cfg,
    detail::ChannelBacking **out) noexcept {
  *out = nullptr;
  if (!valid()) return err_;
  if (!ValidateTopicName(path)) return UMX_ERR_INVALID;

  {
    pal::LockGuard<pal::Mutex> lk(detail::g_proc_reg.Mu());
    detail::ChannelBacking *existing =
        detail::g_proc_reg.FindLocked(domain_, path);
    if (existing) {
      if (existing->mode != ChannelMode::kZeroCopy) {
        return UMX_ERR_QOS_MISMATCH;
      }
      ZeroCopyRing verify_ring;
      const umx_err vrc = verify_ring.Attach(existing->region_view(), cfg);
      if (vrc != UMX_OK) return vrc;
      detail::RetainBacking(existing);
      *out = existing;
      return UMX_OK;
    }

    if (!UseShmForScope(cfg.scope)) {
      ZeroCopyRingConfig eff = cfg;
      if (eff.scope != Scope::kExportable) eff.scope = Scope::kProcess;
      const size_t req = ZeroCopyRing::RequiredBytes(eff);
      if (req == 0u) return UMX_ERR_INVALID;

      auto *b = pal::New<detail::ChannelBacking>();
      if (!b) return UMX_ERR_NO_MEM;
      const umx_err arc = b->heap_reg.Allocate(req, 64u);
      if (arc != UMX_OK) {
        pal::Delete(b);
        return arc;
      }
      const umx_err irc = b->zc_ring.Init(b->heap_reg.view(), eff);
      if (irc != UMX_OK) {
        pal::Delete(b);
        return irc;
      }
      b->mode = ChannelMode::kZeroCopy;
      b->is_shm = false;
      ::memcpy(b->domain, domain_, sizeof(b->domain));
      const size_t plen = ::strlen(path);
      ::memcpy(b->topic, path, plen + 1u);
      detail::g_proc_reg.InsertLocked(b);
      *out = b;
      TrackPinnedBacking(b);
      return UMX_OK;
    }
  }

#if UMX_ENABLE_SHM
  const size_t req = ZeroCopyRing::RequiredBytes(cfg);
  if (req == 0u) return UMX_ERR_INVALID;

  auto *b = pal::New<detail::ChannelBacking>();
  if (!b) return UMX_ERR_NO_MEM;

  ZeroCopyRingConfig mut_cfg = cfg;
  const umx_err orc = b->shm_reg.OpenOrCreate(
      path, req, MakeShmOptions(), &InitShmZcCb, &VerifyShmZcCb, &mut_cfg);
  if (orc != UMX_OK) {
    pal::Delete(b);
    return orc;
  }
  const umx_err arc = b->zc_ring.Attach(b->shm_reg.view(), cfg);
  if (arc != UMX_OK) {
    pal::Delete(b);
    return arc;
  }
  b->mode = ChannelMode::kZeroCopy;
  b->is_shm = true;
  ::memcpy(b->domain, domain_, sizeof(b->domain));
  const size_t plen = ::strlen(path);
  ::memcpy(b->topic, path, plen + 1u);
  *out = b;
  return UMX_OK;
#else
  return UMX_ERR_UNSUPPORTED;
#endif
}

umx_err Node::OpenOrCreateFramePoolBacking(
    const char *path, const FramePoolConfig &cfg,
    detail::ChannelBacking **out) noexcept {
  *out = nullptr;
  if (!valid()) return err_;
  if (!ValidateTopicName(path)) return UMX_ERR_INVALID;

  {
    pal::LockGuard<pal::Mutex> lk(detail::g_proc_reg.Mu());
    detail::ChannelBacking *existing =
        detail::g_proc_reg.FindLocked(domain_, path);
    if (existing) {
      if (existing->mode != ChannelMode::kFramePool) {
        return UMX_ERR_QOS_MISMATCH;
      }
      FramePool verify_pool;
      const umx_err vrc = verify_pool.Attach(existing->region_view(), cfg);
      if (vrc != UMX_OK) return vrc;
      detail::RetainBacking(existing);
      *out = existing;
      return UMX_OK;
    }

    if (!UseShmForScope(cfg.scope)) {
      FramePoolConfig eff = cfg;
      if (eff.scope != Scope::kExportable) eff.scope = Scope::kProcess;
      const size_t req = FramePool::RequiredBytes(eff);
      if (req == 0u) return UMX_ERR_INVALID;

      auto *b = pal::New<detail::ChannelBacking>();
      if (!b) return UMX_ERR_NO_MEM;
      const umx_err arc = b->heap_reg.Allocate(req, 64u);
      if (arc != UMX_OK) {
        pal::Delete(b);
        return arc;
      }
      const umx_err irc = b->frame_pool.Init(b->heap_reg.view(), eff);
      if (irc != UMX_OK) {
        pal::Delete(b);
        return irc;
      }
      b->mode = ChannelMode::kFramePool;
      b->is_shm = false;
      ::memcpy(b->domain, domain_, sizeof(b->domain));
      const size_t plen = ::strlen(path);
      ::memcpy(b->topic, path, plen + 1u);
      detail::g_proc_reg.InsertLocked(b);
      *out = b;
      TrackPinnedBacking(b);
      return UMX_OK;
    }
  }

#if UMX_ENABLE_SHM
  const size_t req = FramePool::RequiredBytes(cfg);
  if (req == 0u) return UMX_ERR_INVALID;

  auto *b = pal::New<detail::ChannelBacking>();
  if (!b) return UMX_ERR_NO_MEM;

  FramePoolConfig mut_cfg = cfg;
  const umx_err orc = b->shm_reg.OpenOrCreate(
      path, req, MakeShmOptions(), &InitShmFramePoolCb, &VerifyShmFramePoolCb,
      &mut_cfg);
  if (orc != UMX_OK) {
    pal::Delete(b);
    return orc;
  }
  const umx_err arc = b->frame_pool.Attach(b->shm_reg.view(), cfg);
  if (arc != UMX_OK) {
    pal::Delete(b);
    return arc;
  }
  b->mode = ChannelMode::kFramePool;
  b->is_shm = true;
  ::memcpy(b->domain, domain_, sizeof(b->domain));
  const size_t plen = ::strlen(path);
  ::memcpy(b->topic, path, plen + 1u);
  *out = b;
  return UMX_OK;
#else
  return UMX_ERR_UNSUPPORTED;
#endif
}

umx_err Node::OpenExistingBacking(const char *path,
                                  detail::ChannelBacking **out) noexcept {
  *out = nullptr;
  if (!valid()) return err_;
  if (!ValidateTopicName(path)) return UMX_ERR_INVALID;

  {
    pal::LockGuard<pal::Mutex> lk(detail::g_proc_reg.Mu());
    detail::ChannelBacking *existing =
        detail::g_proc_reg.FindLocked(domain_, path);
    if (existing) {
      detail::RetainBacking(existing);
      *out = existing;
      return UMX_OK;
    }
  }

#if UMX_ENABLE_SHM
  auto *b = pal::New<detail::ChannelBacking>();
  if (!b) return UMX_ERR_NO_MEM;

  const umx_err orc = b->shm_reg.OpenExisting(
      path, MakeShmOptions(), &VerifyAnyExistingHeaderCb, nullptr,
      /*read_only=*/false);
  if (orc != UMX_OK) {
    pal::Delete(b);
    return orc;
  }

  const auto *c =
      reinterpret_cast<const ChannelContractHeader *>(b->shm_reg.data());
  if (c->channel_mode == static_cast<uint8_t>(ChannelMode::kInline)) {
    InlineRingConfig wild{};
    wild.type_hash = 0u;
    wild.payload_size = c->payload_size;
    wild.payload_align = c->payload_align;
    wild.queue_depth = 0u;  // Wildcard QoS
    const umx_err arc = b->inline_ring.Attach(b->shm_reg.view(), wild);
    if (arc != UMX_OK) {
      pal::Delete(b);
      return arc;
    }
    b->mode = ChannelMode::kInline;
  } else if (c->channel_mode == static_cast<uint8_t>(ChannelMode::kZeroCopy)) {
    ZeroCopyRingConfig wild{};
    wild.type_hash = 0u;
    wild.max_payload_size = 0u;
    wild.payload_align = 4u;
    wild.queue_depth = 0u;  // Wildcard QoS
    const umx_err arc = b->zc_ring.Attach(b->shm_reg.view(), wild);
    if (arc != UMX_OK) {
      pal::Delete(b);
      return arc;
    }
    b->mode = ChannelMode::kZeroCopy;
  } else {
    pal::Delete(b);
    return UMX_ERR_CORRUPTED;
  }

  b->is_shm = true;
  ::memcpy(b->domain, domain_, sizeof(b->domain));
  const size_t plen = ::strlen(path);
  ::memcpy(b->topic, path, plen + 1u);
  *out = b;
  return UMX_OK;
#else
  return UMX_ERR_NOT_FOUND;
#endif
}

BytesPublisher Node::AdvertiseBytes(const char *path, BytesTopicQos qos,
                                    uint32_t type_hash) noexcept {
  if (!valid()) return BytesPublisher(err_);
  ZeroCopyRingConfig cfg{};
  cfg.type_hash = type_hash;
  cfg.max_payload_size = qos.max_payload_size;
  cfg.payload_align = qos.payload_align;
  cfg.queue_depth = qos.queue_depth;
  cfg.arena_bytes = qos.arena_bytes;
  cfg.max_subscribers = qos.max_subscribers;
  cfg.overflow = qos.overflow;
  cfg.durability = qos.durability;
  cfg.scope = qos.scope;
  cfg.encoding = qos.encoding;
  cfg.retention = qos.retention;

  detail::ChannelBacking *backing = nullptr;
  const umx_err rc = OpenOrCreateZeroCopyBacking(path, cfg, &backing);
  if (rc != UMX_OK) return BytesPublisher(rc);

  ZeroCopyWriter writer;
  const umx_err brc =
      writer.Bind(detail::BackingZeroCopyRing(backing), source_id_);
  if (brc != UMX_OK) {
    detail::ReleaseBacking(backing);
    return BytesPublisher(brc);
  }
  return BytesPublisher(backing, static_cast<ZeroCopyWriter &&>(writer));
}

BytesSubscriber Node::SubscribeBytes(const char *path, BytesTopicQos qos,
                                     uint32_t type_hash,
                                     const SubscribeOptions &opts) noexcept {
  if (!valid()) return BytesSubscriber(err_);
  ZeroCopyRingConfig cfg{};
  cfg.type_hash = type_hash;
  cfg.max_payload_size = qos.max_payload_size;
  cfg.payload_align = qos.payload_align;
  cfg.queue_depth = qos.queue_depth;
  cfg.arena_bytes = qos.arena_bytes;
  cfg.max_subscribers = qos.max_subscribers;
  cfg.overflow = qos.overflow;
  cfg.durability = qos.durability;
  cfg.scope = qos.scope;
  cfg.encoding = qos.encoding;
  cfg.retention = qos.retention;

  detail::ChannelBacking *backing = nullptr;
  const umx_err rc = OpenOrCreateZeroCopyBacking(path, cfg, &backing);
  if (rc != UMX_OK) return BytesSubscriber(rc);

  ZeroCopyReader reader;
  const umx_err brc = reader.Bind(detail::BackingZeroCopyRing(backing), opts);
  if (brc != UMX_OK) {
    detail::ReleaseBacking(backing);
    return BytesSubscriber(brc);
  }
  return BytesSubscriber(backing, static_cast<ZeroCopyReader &&>(reader));
}

// ============================================================================
// FrameLoan / FrameView / FramePublisher / FrameSubscriber (Mode C)
// ============================================================================

FrameLoan::FrameLoan(detail::ChannelBacking *b, FramePoolLoan &&l) noexcept
    : backing_(b), loan_(static_cast<FramePoolLoan &&>(l)), err_(UMX_OK) {
  detail::RetainBacking(backing_);
}

FrameLoan::FrameLoan(FrameLoan &&other) noexcept
    : backing_(other.backing_),
      loan_(static_cast<FramePoolLoan &&>(other.loan_)),
      err_(other.err_) {
  other.backing_ = nullptr;
  other.err_ = UMX_ERR_INVALID;
}

FrameLoan &FrameLoan::operator=(FrameLoan &&other) noexcept {
  if (this != &other) {
    Discard();
    backing_ = other.backing_;
    loan_ = static_cast<FramePoolLoan &&>(other.loan_);
    err_ = other.err_;
    other.backing_ = nullptr;
    other.err_ = UMX_ERR_INVALID;
  }
  return *this;
}

umx_err FrameLoan::Send(uint32_t actual_len, uint64_t stamp_ns,
                        uint16_t flags) noexcept {
  if (!valid()) return err_ != UMX_OK ? err_ : UMX_ERR_INVALID;
  const umx_err rc = loan_.Send(actual_len, stamp_ns, flags);
  detail::ReleaseBacking(backing_);
  backing_ = nullptr;
  err_ = UMX_ERR_INVALID;
  return rc;
}

void FrameLoan::Discard() noexcept {
  loan_.Discard();
  if (backing_) {
    detail::ReleaseBacking(backing_);
    backing_ = nullptr;
  }
}

FrameView::FrameView(detail::ChannelBacking *b, FramePoolView &&v) noexcept
    : backing_(b), view_(static_cast<FramePoolView &&>(v)) {
  detail::RetainBacking(backing_);
}

FrameView::FrameView(FrameView &&other) noexcept
    : backing_(other.backing_),
      view_(static_cast<FramePoolView &&>(other.view_)) {
  other.backing_ = nullptr;
}

FrameView &FrameView::operator=(FrameView &&other) noexcept {
  if (this != &other) {
    Release();
    backing_ = other.backing_;
    view_ = static_cast<FramePoolView &&>(other.view_);
    other.backing_ = nullptr;
  }
  return *this;
}

void FrameView::Release() noexcept {
  view_.Release();
  if (backing_) {
    detail::ReleaseBacking(backing_);
    backing_ = nullptr;
  }
}

FramePublisher::FramePublisher(detail::ChannelBacking *b,
                               FramePoolWriter &&w) noexcept
    : backing_(b), writer_(static_cast<FramePoolWriter &&>(w)), err_(UMX_OK) {}

FramePublisher::FramePublisher(FramePublisher &&other) noexcept
    : backing_(other.backing_),
      writer_(static_cast<FramePoolWriter &&>(other.writer_)),
      err_(other.err_) {
  other.backing_ = nullptr;
  other.err_ = UMX_ERR_INVALID;
}

FramePublisher &FramePublisher::operator=(FramePublisher &&other) noexcept {
  if (this != &other) {
    Close();
    backing_ = other.backing_;
    writer_ = static_cast<FramePoolWriter &&>(other.writer_);
    err_ = other.err_;
    other.backing_ = nullptr;
    other.err_ = UMX_ERR_INVALID;
  }
  return *this;
}

void FramePublisher::Close() noexcept {
  writer_.Close();
  if (backing_) {
    detail::ReleaseBacking(backing_);
    backing_ = nullptr;
  }
}

FrameLoan FramePublisher::LoanFrame() noexcept {
  if (!valid()) return FrameLoan(err_ != UMX_OK ? err_ : UMX_ERR_INVALID);
  FramePoolLoan raw_loan;
  const umx_err rc = writer_.LoanFrame(&raw_loan);
  if (rc != UMX_OK) return FrameLoan(rc);
  return FrameLoan(backing_, static_cast<FramePoolLoan &&>(raw_loan));
}

umx_err FramePublisher::Publish(const void *data, uint32_t len,
                                uint64_t stamp_ns, uint16_t flags) noexcept {
  if (!valid()) return err_ != UMX_OK ? err_ : UMX_ERR_INVALID;
  return writer_.Publish(data, len, stamp_ns, flags);
}

FrameSubscriber::FrameSubscriber(detail::ChannelBacking *b,
                                 FramePoolReader &&r) noexcept
    : backing_(b), reader_(static_cast<FramePoolReader &&>(r)), err_(UMX_OK) {}

FrameSubscriber::FrameSubscriber(FrameSubscriber &&other) noexcept
    : backing_(other.backing_),
      reader_(static_cast<FramePoolReader &&>(other.reader_)),
      max_age_ns_(other.max_age_ns_),
      expired_count_(other.expired_count_),
      err_(other.err_) {
  other.backing_ = nullptr;
  other.max_age_ns_ = 0u;
  other.expired_count_ = 0u;
  other.err_ = UMX_ERR_INVALID;
}

FrameSubscriber &FrameSubscriber::operator=(FrameSubscriber &&other) noexcept {
  if (this != &other) {
    Close();
    backing_ = other.backing_;
    reader_ = static_cast<FramePoolReader &&>(other.reader_);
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

void FrameSubscriber::Close() noexcept {
  reader_.Close();
  if (backing_) {
    detail::ReleaseBacking(backing_);
    backing_ = nullptr;
  }
}

umx_err FrameSubscriber::WaitForData(
    int64_t timeout_ns, const std::atomic<bool> *cancel) const noexcept {
  if (!valid()) return err_ != UMX_OK ? err_ : UMX_ERR_INVALID;
  return reader_.WaitForData(timeout_ns, cancel);
}

umx_err FrameSubscriber::TryTakeView(FrameView *out_view) noexcept {
  if (!valid() || !out_view) return UMX_ERR_INVALID;
  for (;;) {
    FramePoolView raw_view;
    const umx_err rc = reader_.TryTakeView(&raw_view);
    if (rc != UMX_OK) return rc;
    if (max_age_ns_ > 0u) {
      const uint64_t now = pal::MonotonicTimeNs();
      if (now > raw_view.meta().published_ns &&
          (now - raw_view.meta().published_ns) > max_age_ns_) {
        ++expired_count_;
        continue;
      }
    }
    *out_view = FrameView(backing_, static_cast<FramePoolView &&>(raw_view));
    return UMX_OK;
  }
}

umx_err FrameSubscriber::TakeView(FrameView *out_view, int64_t timeout_ns,
                                  const std::atomic<bool> *cancel) noexcept {
  if (!valid() || !out_view) return UMX_ERR_INVALID;
  const bool infinite = (timeout_ns < 0);
  const uint64_t deadline =
      (timeout_ns > 0)
          ? (pal::MonotonicTimeNs() + static_cast<uint64_t>(timeout_ns))
          : 0u;
  for (;;) {
    const umx_err rc = TryTakeView(out_view);
    if (rc != UMX_ERR_EMPTY) return rc;
    if (timeout_ns == 0) return UMX_ERR_TIMEOUT;
    int64_t rem = -1;
    if (!infinite) {
      const uint64_t now = pal::MonotonicTimeNs();
      if (now >= deadline) return UMX_ERR_TIMEOUT;
      rem = static_cast<int64_t>(deadline - now);
    }
    const umx_err wrc = reader_.WaitForData(rem, cancel);
    if (wrc != UMX_OK) return wrc;
  }
}

FramePublisher Node::AdvertiseFrames(const char *path, FrameTopicQos qos,
                                     uint32_t type_hash) noexcept {
  if (!valid()) return FramePublisher(err_);
  FramePoolConfig cfg{};
  cfg.type_hash = type_hash;
  cfg.frame_bytes = qos.frame_bytes;
  cfg.slot_count = qos.slot_count;
  cfg.payload_align = qos.payload_align;
  cfg.max_subscribers = qos.max_subscribers;
  cfg.durability = qos.durability;
  cfg.scope = qos.scope;
  cfg.encoding = qos.encoding;

  detail::ChannelBacking *backing = nullptr;
  const umx_err rc = OpenOrCreateFramePoolBacking(path, cfg, &backing);
  if (rc != UMX_OK) return FramePublisher(rc);

  FramePoolWriter writer;
  const umx_err brc =
      writer.Bind(detail::BackingFramePool(backing), source_id_);
  if (brc != UMX_OK) {
    detail::ReleaseBacking(backing);
    return FramePublisher(brc);
  }
  return FramePublisher(backing, static_cast<FramePoolWriter &&>(writer));
}

FrameSubscriber Node::SubscribeFrames(const char *path, FrameTopicQos qos,
                                      uint32_t type_hash,
                                      ConsumePolicy policy) noexcept {
  if (!valid()) return FrameSubscriber(err_);
  FramePoolConfig cfg{};
  cfg.type_hash = type_hash;
  cfg.frame_bytes = qos.frame_bytes;
  cfg.slot_count = qos.slot_count;
  cfg.payload_align = qos.payload_align;
  cfg.max_subscribers = qos.max_subscribers;
  cfg.durability = qos.durability;
  cfg.scope = qos.scope;
  cfg.encoding = qos.encoding;

  detail::ChannelBacking *backing = nullptr;
  const umx_err rc = OpenOrCreateFramePoolBacking(path, cfg, &backing);
  if (rc != UMX_OK) return FrameSubscriber(rc);

  FramePoolReader reader;
  const umx_err brc = reader.Bind(detail::BackingFramePool(backing), policy);
  if (brc != UMX_OK) {
    detail::ReleaseBacking(backing);
    return FrameSubscriber(brc);
  }
  return FrameSubscriber(backing, static_cast<FramePoolReader &&>(reader));
}

RawPublisher Node::AdvertiseRaw(const char *path) noexcept {
  if (!valid()) return RawPublisher(err_);
  detail::ChannelBacking *backing = nullptr;
  const umx_err rc = OpenExistingBacking(path, &backing);
  if (rc != UMX_OK) return RawPublisher(rc);

  if (backing->mode == ChannelMode::kInline) {
    InlineWriter writer;
    const umx_err brc = writer.Bind(backing->inline_ring, source_id_);
    if (brc != UMX_OK) {
      detail::ReleaseBacking(backing);
      return RawPublisher(brc);
    }
    return RawPublisher(backing, static_cast<InlineWriter &&>(writer));
  }
  if (backing->mode == ChannelMode::kZeroCopy) {
    ZeroCopyWriter writer;
    const umx_err brc = writer.Bind(backing->zc_ring, source_id_);
    if (brc != UMX_OK) {
      detail::ReleaseBacking(backing);
      return RawPublisher(brc);
    }
    return RawPublisher(backing, static_cast<ZeroCopyWriter &&>(writer));
  }
  detail::ReleaseBacking(backing);
  return RawPublisher(UMX_ERR_UNSUPPORTED);
}

RawPublisher Node::AdvertiseRaw(const char *path,
                                const RawChannelConfig &cfg) noexcept {
  if (!valid()) return RawPublisher(err_);
  if (cfg.mode == ChannelMode::kInline) {
    InlineRingConfig icfg{};
    icfg.type_hash = cfg.type_hash;
    icfg.payload_size = cfg.payload_size;
    icfg.payload_align = cfg.payload_align;
    icfg.queue_depth = cfg.queue_depth;
    icfg.overflow = cfg.overflow;
    icfg.durability = cfg.durability;
    icfg.scope = cfg.scope;
    icfg.encoding = cfg.encoding;
    icfg.retention = cfg.retention;

    detail::ChannelBacking *backing = nullptr;
    const umx_err rc = OpenOrCreateInlineBacking(path, icfg, &backing);
    if (rc != UMX_OK) return RawPublisher(rc);

    InlineWriter writer;
    const umx_err brc =
        writer.Bind(detail::BackingInlineRing(backing), source_id_);
    if (brc != UMX_OK) {
      detail::ReleaseBacking(backing);
      return RawPublisher(brc);
    }
    return RawPublisher(backing, static_cast<InlineWriter &&>(writer));
  }

  ZeroCopyRingConfig zcfg{};
  zcfg.type_hash = cfg.type_hash;
  zcfg.max_payload_size = cfg.payload_size;
  zcfg.payload_align = cfg.payload_align;
  zcfg.queue_depth = cfg.queue_depth;
  zcfg.arena_bytes = cfg.arena_bytes;
  zcfg.max_subscribers = cfg.max_subscribers;
  zcfg.overflow = cfg.overflow;
  zcfg.durability = cfg.durability;
  zcfg.scope = cfg.scope;
  zcfg.encoding = cfg.encoding;
  zcfg.retention = cfg.retention;

  detail::ChannelBacking *backing = nullptr;
  const umx_err rc = OpenOrCreateZeroCopyBacking(path, zcfg, &backing);
  if (rc != UMX_OK) return RawPublisher(rc);

  ZeroCopyWriter writer;
  const umx_err brc =
      writer.Bind(detail::BackingZeroCopyRing(backing), source_id_);
  if (brc != UMX_OK) {
    detail::ReleaseBacking(backing);
    return RawPublisher(brc);
  }
  return RawPublisher(backing, static_cast<ZeroCopyWriter &&>(writer));
}

RawSubscriber Node::SubscribeRaw(const char *path,
                                 const SubscribeOptions &opts) noexcept {
  if (!valid()) return RawSubscriber(err_);
  detail::ChannelBacking *backing = nullptr;
  const umx_err rc = OpenExistingBacking(path, &backing);
  if (rc != UMX_OK) return RawSubscriber(rc);

  if (backing->mode == ChannelMode::kInline) {
    InlineReader reader;
    const umx_err brc = reader.Bind(backing->inline_ring, opts);
    if (brc != UMX_OK) {
      detail::ReleaseBacking(backing);
      return RawSubscriber(brc);
    }
    return RawSubscriber(backing, static_cast<InlineReader &&>(reader));
  }

  if (backing->mode == ChannelMode::kZeroCopy) {
    ZeroCopyReader reader;
    const umx_err brc = reader.Bind(backing->zc_ring, opts);
    if (brc != UMX_OK) {
      detail::ReleaseBacking(backing);
      return RawSubscriber(brc);
    }
    return RawSubscriber(backing, static_cast<ZeroCopyReader &&>(reader));
  }
  detail::ReleaseBacking(backing);
  return RawSubscriber(UMX_ERR_UNSUPPORTED);
}

RawSubscriber Node::SubscribeRaw(const char *path, const RawChannelConfig &cfg,
                                 const SubscribeOptions &opts) noexcept {
  if (!valid()) return RawSubscriber(err_);
  if (cfg.mode == ChannelMode::kInline) {
    InlineRingConfig icfg{};
    icfg.type_hash = cfg.type_hash;
    icfg.payload_size = cfg.payload_size;
    icfg.payload_align = cfg.payload_align;
    icfg.queue_depth = cfg.queue_depth;
    icfg.overflow = cfg.overflow;
    icfg.durability = cfg.durability;
    icfg.scope = cfg.scope;
    icfg.encoding = cfg.encoding;
    icfg.retention = cfg.retention;

    detail::ChannelBacking *backing = nullptr;
    const umx_err rc = OpenOrCreateInlineBacking(path, icfg, &backing);
    if (rc != UMX_OK) return RawSubscriber(rc);

    InlineReader reader;
    const umx_err brc =
        reader.Bind(detail::BackingInlineRing(backing), opts);
    if (brc != UMX_OK) {
      detail::ReleaseBacking(backing);
      return RawSubscriber(brc);
    }
    return RawSubscriber(backing, static_cast<InlineReader &&>(reader));
  }

  ZeroCopyRingConfig zcfg{};
  zcfg.type_hash = cfg.type_hash;
  zcfg.max_payload_size = cfg.payload_size;
  zcfg.payload_align = cfg.payload_align;
  zcfg.queue_depth = cfg.queue_depth;
  zcfg.arena_bytes = cfg.arena_bytes;
  zcfg.max_subscribers = cfg.max_subscribers;
  zcfg.overflow = cfg.overflow;
  zcfg.durability = cfg.durability;
  zcfg.scope = cfg.scope;
  zcfg.encoding = cfg.encoding;
  zcfg.retention = cfg.retention;

  detail::ChannelBacking *backing = nullptr;
  const umx_err rc = OpenOrCreateZeroCopyBacking(path, zcfg, &backing);
  if (rc != UMX_OK) return RawSubscriber(rc);

  ZeroCopyReader reader;
  const umx_err brc =
      reader.Bind(detail::BackingZeroCopyRing(backing), opts);
  if (brc != UMX_OK) {
    detail::ReleaseBacking(backing);
    return RawSubscriber(brc);
  }
  return RawSubscriber(backing, static_cast<ZeroCopyReader &&>(reader));
}

umx_err Node::RegisterStaticInline(const char *path, void *buffer, size_t size,
                                   const InlineRingConfig &cfg) noexcept {
  if (!valid()) return err_;
  if (!ValidateTopicName(path) || !buffer || size == 0u) {
    return UMX_ERR_INVALID;
  }

  InlineRingConfig eff = cfg;
  if (eff.scope != Scope::kExportable) eff.scope = Scope::kProcess;

  pal::LockGuard<pal::Mutex> lk(detail::g_proc_reg.Mu());
  if (detail::g_proc_reg.FindLocked(domain_, path) != nullptr) {
    return UMX_ERR_EXIST;
  }

  auto *b = pal::New<detail::ChannelBacking>();
  if (!b) return UMX_ERR_NO_MEM;
  const umx_err src = b->static_reg.Attach(buffer, size, 64u, /*zero_init=*/true);
  if (src != UMX_OK) {
    pal::Delete(b);
    return src;
  }
  const umx_err irc = b->inline_ring.Init(b->static_reg.view(), eff);
  if (irc != UMX_OK) {
    pal::Delete(b);
    return irc;
  }

  b->mode = ChannelMode::kInline;
  b->is_static = true;
  b->is_shm = false;
  ::memcpy(b->domain, domain_, sizeof(b->domain));
  const size_t plen = ::strlen(path);
  ::memcpy(b->topic, path, plen + 1u);
  detail::g_proc_reg.InsertLocked(b);

  // Transfer initial refcount=1 ownership to Node's pinned list.
  auto *pnode = pal::New<PinnedListNode>();
  if (!pnode) {
    detail::g_proc_reg.UnlinkLocked(b);
    pal::Delete(b);
    return UMX_ERR_NO_MEM;
  }
  pnode->backing = b;
  pnode->next = pinned_head_;
  pinned_head_ = pnode;
  return UMX_OK;
}

umx_err Node::RegisterStaticZeroCopy(const char *path, void *buffer,
                                     size_t size,
                                     const ZeroCopyRingConfig &cfg) noexcept {
  if (!valid()) return err_;
  if (!ValidateTopicName(path) || !buffer || size == 0u) {
    return UMX_ERR_INVALID;
  }

  ZeroCopyRingConfig eff = cfg;
  if (eff.scope != Scope::kExportable) eff.scope = Scope::kProcess;

  pal::LockGuard<pal::Mutex> lk(detail::g_proc_reg.Mu());
  if (detail::g_proc_reg.FindLocked(domain_, path) != nullptr) {
    return UMX_ERR_EXIST;
  }

  auto *b = pal::New<detail::ChannelBacking>();
  if (!b) return UMX_ERR_NO_MEM;
  const umx_err src = b->static_reg.Attach(buffer, size, 64u, /*zero_init=*/true);
  if (src != UMX_OK) {
    pal::Delete(b);
    return src;
  }
  const umx_err irc = b->zc_ring.Init(b->static_reg.view(), eff);
  if (irc != UMX_OK) {
    pal::Delete(b);
    return irc;
  }

  b->mode = ChannelMode::kZeroCopy;
  b->is_static = true;
  b->is_shm = false;
  ::memcpy(b->domain, domain_, sizeof(b->domain));
  const size_t plen = ::strlen(path);
  ::memcpy(b->topic, path, plen + 1u);
  detail::g_proc_reg.InsertLocked(b);

  auto *pnode = pal::New<PinnedListNode>();
  if (!pnode) {
    detail::g_proc_reg.UnlinkLocked(b);
    pal::Delete(b);
    return UMX_ERR_NO_MEM;
  }
  pnode->backing = b;
  pnode->next = pinned_head_;
  pinned_head_ = pnode;
  return UMX_OK;
}

umx_err Node::RegisterStaticFramePool(const char *path, void *buffer,
                                      size_t size,
                                      const FramePoolConfig &cfg) noexcept {
  if (!valid()) return err_;
  if (!ValidateTopicName(path) || !buffer || size == 0u) {
    return UMX_ERR_INVALID;
  }

  FramePoolConfig eff = cfg;
  if (eff.scope != Scope::kExportable) eff.scope = Scope::kProcess;

  pal::LockGuard<pal::Mutex> lk(detail::g_proc_reg.Mu());
  if (detail::g_proc_reg.FindLocked(domain_, path) != nullptr) {
    return UMX_ERR_EXIST;
  }

  auto *b = pal::New<detail::ChannelBacking>();
  if (!b) return UMX_ERR_NO_MEM;
  const umx_err src = b->static_reg.Attach(buffer, size, 64u, /*zero_init=*/true);
  if (src != UMX_OK) {
    pal::Delete(b);
    return src;
  }
  const umx_err irc = b->frame_pool.Init(b->static_reg.view(), eff);
  if (irc != UMX_OK) {
    pal::Delete(b);
    return irc;
  }

  b->mode = ChannelMode::kFramePool;
  b->is_static = true;
  b->is_shm = false;
  ::memcpy(b->domain, domain_, sizeof(b->domain));
  const size_t plen = ::strlen(path);
  ::memcpy(b->topic, path, plen + 1u);
  detail::g_proc_reg.InsertLocked(b);

  auto *pnode = pal::New<PinnedListNode>();
  if (!pnode) {
    detail::g_proc_reg.UnlinkLocked(b);
    pal::Delete(b);
    return UMX_ERR_NO_MEM;
  }
  pnode->backing = b;
  pnode->next = pinned_head_;
  pinned_head_ = pnode;
  return UMX_OK;
}

umx_err Node::ListTopics(const char *prefix, TopicListCallback cb,
                         void *ctx) const noexcept {
  if (!valid() || !cb) return UMX_ERR_INVALID;

  // 1. Snapshot intra-process topics outside callback invocation to prevent lock recursion.
  TopicInfo *snap = nullptr;
  size_t snap_count = 0u;
  {
    pal::LockGuard<pal::Mutex> lk(detail::g_proc_reg.Mu());
    size_t matches = 0u;
    for (detail::ChannelBacking *cur = detail::g_proc_reg.head; cur != nullptr;
         cur = cur->next) {
      if (::strcmp(cur->domain, domain_) == 0 &&
          MatchesTopicPrefix(cur->topic, prefix)) {
        ++matches;
      }
    }
    if (matches > 0u) {
      snap = static_cast<TopicInfo *>(
          pal::AllocAligned(matches * sizeof(TopicInfo), alignof(TopicInfo)));
      if (!snap) return UMX_ERR_NO_MEM;
      for (detail::ChannelBacking *cur = detail::g_proc_reg.head;
           cur != nullptr && snap_count < matches; cur = cur->next) {
        if (::strcmp(cur->domain, domain_) == 0 &&
            MatchesTopicPrefix(cur->topic, prefix)) {
          const ChannelContractHeader *c = detail::BackingContract(cur);
          const ChannelHotHeader *h =
              (cur->mode == ChannelMode::kInline)
                  ? cur->inline_ring.hot()
                  : ((cur->mode == ChannelMode::kFramePool)
                         ? cur->frame_pool.hot()
                         : cur->zc_ring.hot());
          if (c && h) {
            FillTopicInfoFromHeaders(cur->topic, c, h, false,
                                     &snap[snap_count++]);
          }
        }
      }
    }
  }

  bool keep_going = true;
  for (size_t i = 0u; i < snap_count; ++i) {
    if (!cb(&snap[i], ctx)) {
      keep_going = false;
      break;
    }
  }
  (void)keep_going;

#if UMX_ENABLE_SHM
  if (keep_going) {
    const ShmOpenOptions sopts = MakeShmOptions();
    char dir_path[kMaxShmPathLength];
    if (ShmRegion::ResolveDomainDir(sopts, dir_path, sizeof(dir_path)) ==
        UMX_OK) {
      DIR *dir = ::opendir(dir_path);
      if (dir) {
        struct dirent *ent = nullptr;
        while (keep_going && (ent = ::readdir(dir)) != nullptr) {
          char topic_buf[kMaxTopicLength + 1u];
          if (!DecodeTopicFilename(ent->d_name, topic_buf, sizeof(topic_buf))) {
            continue;
          }
          if (!MatchesTopicPrefix(topic_buf, prefix)) {
            continue;
          }
          bool dup = false;
          for (size_t i = 0u; i < snap_count; ++i) {
            if (::strcmp(snap[i].topic, topic_buf) == 0) {
              dup = true;
              break;
            }
          }
          if (dup) continue;

          ShmRegion probe;
          if (probe.OpenExisting(topic_buf, sopts, &VerifyAnyExistingHeaderCb,
                                 nullptr, /*read_only=*/true) == UMX_OK) {
            const auto *c = reinterpret_cast<const ChannelContractHeader *>(
                probe.data());
            const auto *h = reinterpret_cast<const ChannelHotHeader *>(
                probe.data() + sizeof(ChannelContractHeader));
            TopicInfo info{};
            FillTopicInfoFromHeaders(topic_buf, c, h, /*is_shm=*/true, &info);
            probe.Close();
            if (!cb(&info, ctx)) {
              keep_going = false;
            }
          }
        }
        ::closedir(dir);
      }
    }
  }
#endif

  if (snap) {
    pal::FreeAligned(snap);
  }
  return UMX_OK;
}

umx_err Node::UnlinkTopic(const char *path) const noexcept {
  if (!valid()) return err_;
  return ShmRegion::UnlinkTopic(path, MakeShmOptions());
}

}  // namespace umx
