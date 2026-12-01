#include <umx/easy.h>

#include <new>
#include <stdlib.h>
#include <string.h>

namespace umx {

namespace {

struct CachedPub {
  char topic[kMaxTopicLength + 1u]{};
  uint32_t type_hash{0u};
  RawPublisher pub{};
  CachedPub *next{nullptr};
};

struct CachedSub {
  char topic[kMaxTopicLength + 1u]{};
  uint32_t type_hash{0u};
  RawSubscriber sub{};
  CachedSub *next{nullptr};
};

struct EasyRuntime {
  std::atomic<uint32_t> mu_init{0u};
  alignas(pal::Mutex) uint8_t mu_raw[sizeof(pal::Mutex)];

  bool has_custom_opts{false};
  char custom_domain[kMaxDomainLength + 1u]{};
#if UMX_ENABLE_SHM
  char custom_shm_dir[kMaxShmPathLength]{};
#endif
  uint32_t custom_source_id{0u};
  uint32_t custom_shm_mode{0600u};

  bool atexit_registered{false};
  Node *node{nullptr};
  AsyncDispatcher *disp{nullptr};
  CachedPub *pubs_head{nullptr};
  CachedSub *subs_head{nullptr};

  pal::Mutex &Mu() noexcept {
    if (UMX_LIKELY(mu_init.load(std::memory_order_acquire) == 2u)) {
      return *reinterpret_cast<pal::Mutex *>(mu_raw);
    }
    uint32_t expected = 0u;
    if (mu_init.compare_exchange_strong(expected, 1u,
                                        std::memory_order_acq_rel,
                                        std::memory_order_acquire)) {
      ::new (mu_raw) pal::Mutex();
      mu_init.store(2u, std::memory_order_release);
      return *reinterpret_cast<pal::Mutex *>(mu_raw);
    }
    while (mu_init.load(std::memory_order_acquire) != 2u) {
      pal::CpuRelax();
    }
    return *reinterpret_cast<pal::Mutex *>(mu_raw);
  }

  umx_err EnsureNodeLocked() noexcept {
    if (node) return UMX_OK;
    NodeOptions opts{};
    if (has_custom_opts) {
      if (custom_domain[0] != '\0') opts.domain = custom_domain;
#if UMX_ENABLE_SHM
      if (custom_shm_dir[0] != '\0') opts.shm_dir = custom_shm_dir;
#endif
      opts.source_id = custom_source_id;
      opts.shm_file_mode = custom_shm_mode;
    }
    Node *n = pal::New<Node>(opts);
    if (!n) return UMX_ERR_NO_MEM;
    if (!n->valid()) {
      const umx_err err = n->error();
      pal::Delete(n);
      return err;
    }
    node = n;
#if UMX_ENABLE_SHM
    if (!atexit_registered) {
      atexit_registered = true;
      ::atexit(&easy::Shutdown);
    }
#endif
    return UMX_OK;
  }

  void ClearCachesLocked() noexcept {
    CachedPub *p = pubs_head;
    pubs_head = nullptr;
    while (p) {
      CachedPub *nxt = p->next;
      pal::Delete(p);
      p = nxt;
    }
    CachedSub *s = subs_head;
    subs_head = nullptr;
    while (s) {
      CachedSub *nxt = s->next;
      pal::Delete(s);
      s = nxt;
    }
  }
};

EasyRuntime g_easy;

}  // namespace

void SubscriptionGuard::Unsubscribe() noexcept {
  if (handle_.valid()) {
    detail::EasyRemoveEventHandle(handle_);
    handle_ = EventHandle{};
  }
  if (owned_sub_ && destroy_sub_) {
    destroy_sub_(owned_sub_);
  }
  owned_sub_ = nullptr;
  destroy_sub_ = nullptr;
  err_ = UMX_ERR_INVALID;
}

namespace easy {

umx_err Configure(const NodeOptions &opts) noexcept {
  pal::LockGuard<pal::Mutex> lk(g_easy.Mu());
  if (g_easy.node != nullptr) {
    return UMX_ERR_BUSY;
  }
  g_easy.custom_domain[0] = '\0';
  if (opts.domain && opts.domain[0] != '\0') {
    if (!ValidateDomainName(opts.domain)) return UMX_ERR_INVALID;
    const size_t len = ::strlen(opts.domain);
    ::memcpy(g_easy.custom_domain, opts.domain, len + 1u);
  }
#if UMX_ENABLE_SHM
  g_easy.custom_shm_dir[0] = '\0';
  if (opts.shm_dir && opts.shm_dir[0] != '\0') {
    const size_t len = ::strlen(opts.shm_dir);
    if (len >= sizeof(g_easy.custom_shm_dir)) return UMX_ERR_INVALID;
    ::memcpy(g_easy.custom_shm_dir, opts.shm_dir, len + 1u);
  }
#endif
  g_easy.custom_source_id = opts.source_id;
  g_easy.custom_shm_mode =
      (opts.shm_file_mode != 0u) ? opts.shm_file_mode : 0600u;
  g_easy.has_custom_opts = true;
  return UMX_OK;
}

void Shutdown() noexcept {
  if (g_easy.mu_init.load(std::memory_order_acquire) != 2u) {
    return;
  }
  AsyncDispatcher *disp_to_stop = nullptr;
  Node *node_to_delete = nullptr;
  {
    pal::LockGuard<pal::Mutex> lk(g_easy.Mu());
    disp_to_stop = g_easy.disp;
    g_easy.disp = nullptr;
  }
  // Stop dispatcher outside g_easy.Mu() so in-flight callbacks calling Publish()
  // never deadlock with Shutdown().
  if (disp_to_stop) {
    disp_to_stop->Stop();
    pal::Delete(disp_to_stop);
  }
  {
    pal::LockGuard<pal::Mutex> lk(g_easy.Mu());
    g_easy.ClearCachesLocked();
    node_to_delete = g_easy.node;
    g_easy.node = nullptr;
    g_easy.has_custom_opts = false;
  }
  if (node_to_delete) {
    pal::Delete(node_to_delete);
  }
}

}  // namespace easy

namespace detail {

umx_err EasyPublishInline(const char *path, const RawChannelConfig &cfg,
                          const void *data, uint32_t len, uint64_t stamp_ns,
                          uint16_t flags) noexcept {
  if (!path || !data) return UMX_ERR_INVALID;
  pal::LockGuard<pal::Mutex> lk(g_easy.Mu());
  const umx_err nrc = g_easy.EnsureNodeLocked();
  if (nrc != UMX_OK) return nrc;

  for (CachedPub *p = g_easy.pubs_head; p != nullptr; p = p->next) {
    if (::strcmp(p->topic, path) == 0) {
      if (cfg.type_hash != 0u && p->type_hash != cfg.type_hash) {
        return UMX_ERR_TYPE_MISMATCH;
      }
      return p->pub.Publish(data, len, stamp_ns, flags);
    }
  }

  RawPublisher pub = g_easy.node->AdvertiseRaw(path, cfg);
  if (!pub) return pub.error();

  auto *entry = pal::New<CachedPub>();
  if (!entry) return UMX_ERR_NO_MEM;
  const size_t tlen = ::strlen(path);
  ::memcpy(entry->topic, path, tlen + 1u);
  entry->type_hash = cfg.type_hash;
  entry->pub = static_cast<RawPublisher &&>(pub);
  entry->next = g_easy.pubs_head;
  g_easy.pubs_head = entry;

  return entry->pub.Publish(data, len, stamp_ns, flags);
}

umx_err EasyReadInline(const char *path, const RawChannelConfig &cfg,
                       void *out_data, uint32_t len,
                       SampleMeta *meta_out) noexcept {
  if (!path || !out_data) return UMX_ERR_INVALID;
  pal::LockGuard<pal::Mutex> lk(g_easy.Mu());
  const umx_err nrc = g_easy.EnsureNodeLocked();
  if (nrc != UMX_OK) return nrc;

  for (CachedSub *s = g_easy.subs_head; s != nullptr; s = s->next) {
    if (::strcmp(s->topic, path) == 0) {
      if (cfg.type_hash != 0u && s->type_hash != cfg.type_hash) {
        return UMX_ERR_TYPE_MISMATCH;
      }
      return s->sub.TryTake(out_data, len, meta_out);
    }
  }

  RawSubscriber sub =
      g_easy.node->SubscribeRaw(path, cfg, ConsumePolicy::kLatest);
  if (!sub) return sub.error();

  auto *entry = pal::New<CachedSub>();
  if (!entry) return UMX_ERR_NO_MEM;
  const size_t tlen = ::strlen(path);
  ::memcpy(entry->topic, path, tlen + 1u);
  entry->type_hash = cfg.type_hash;
  entry->sub = static_cast<RawSubscriber &&>(sub);
  entry->next = g_easy.subs_head;
  g_easy.subs_head = entry;

  return entry->sub.TryTake(out_data, len, meta_out);
}

umx_err EasyWaitReadInline(const char *path, const RawChannelConfig &cfg,
                           void *out_data, uint32_t len, int64_t timeout_ns,
                           SampleMeta *meta_out) noexcept {
  if (!path || !out_data) return UMX_ERR_INVALID;
  RawSubscriber local_sub;
  {
    pal::LockGuard<pal::Mutex> lk(g_easy.Mu());
    const umx_err nrc = g_easy.EnsureNodeLocked();
    if (nrc != UMX_OK) return nrc;
    local_sub = g_easy.node->SubscribeRaw(path, cfg, ConsumePolicy::kLatest);
    if (!local_sub) return local_sub.error();
  }
  return local_sub.Take(out_data, len, timeout_ns, meta_out);
}

umx_err EasyEnsureNodeAndDispatcher(Node **out_node,
                                    AsyncDispatcher **out_disp) noexcept {
  if (!out_node || !out_disp) return UMX_ERR_INVALID;
  pal::LockGuard<pal::Mutex> lk(g_easy.Mu());
  const umx_err nrc = g_easy.EnsureNodeLocked();
  if (nrc != UMX_OK) return nrc;

  if (!g_easy.disp) {
    auto *d = pal::New<AsyncDispatcher>();
    if (!d) return UMX_ERR_NO_MEM;
    const umx_err src = d->Start();
    if (src != UMX_OK) {
      pal::Delete(d);
      return src;
    }
    g_easy.disp = d;
  }

  *out_node = g_easy.node;
  *out_disp = g_easy.disp;
  return UMX_OK;
}

void EasyRemoveEventHandle(EventHandle handle) noexcept {
  if (g_easy.mu_init.load(std::memory_order_acquire) != 2u) {
    return;
  }
  AsyncDispatcher *d = nullptr;
  {
    pal::LockGuard<pal::Mutex> lk(g_easy.Mu());
    d = g_easy.disp;
  }
  // Unlock g_easy.Mu() BEFORE Remove() so an in-flight callback calling
  // umx::Publish()/umx::Read() can never deadlock!
  if (d) {
    (void)d->Remove(handle);
  }
}

}  // namespace detail

}  // namespace umx
