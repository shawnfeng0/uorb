/**
 * @file event_loop.h
 * Three-in-one zero-thread EventLoop (OnData + OnDataWithDeadline + AddPeriodic)
 * and explicit single-thread AsyncDispatcher for UMX.
 *
 * Design guarantees:
 *   - ZERO implicit background threads in EventLoop (AsyncDispatcher starts a
 *     single thread only when the user explicitly calls Start()).
 *   - C++14, -fno-exceptions -fno-rtti, zero STL containers, zero OS headers.
 *   - Single-syscall multi-channel waiting via WaitAnyChannel (Linux 5.16+
 *     SYS_futex_waitv) with an embedded Eventcount wakeup bell for instant Stop()
 *     and dynamic Add/Remove wakeup across Linux, macOS, Zephyr, and NuttX.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <atomic>
#include <new>
#include <type_traits>
#include <utility>

#include <umx/channel_header.h>
#include <umx/node.h>
#include <umx/types.h>
#include <umx/wake.h>
#include <umx_pal/pal.h>

namespace umx {

struct EventHandle {
  uint32_t id{0u};

  bool valid() const noexcept { return id != 0u; }
  explicit operator bool() const noexcept { return valid(); }
  bool operator==(const EventHandle &rhs) const noexcept { return id == rhs.id; }
  bool operator!=(const EventHandle &rhs) const noexcept { return id != rhs.id; }
};

struct GroupWatchOptions {
  ConsumePolicy policy{ConsumePolicy::kSequential};
  uint64_t poll_interval_ns{200ULL * pal::kNsPerMs};  ///< 0 => scan once at attach only
  uint64_t max_age_ns{0u};                            ///< Optional Lifespan per member
};

namespace detail {

/// Lightweight move-only callable container with 32-byte inline SBO.
/// Zero STL, zero RTTI, zero exceptions; falls back to umx::pal::Alloc only
/// when a capturing lambda exceeds 32 bytes.
template <typename Sig>
class Callback;

template <typename Ret, typename... Args>
class Callback<Ret(Args...)> {
 public:
  static constexpr size_t kSboBytes = 32u;

  Callback() noexcept = default;

  ~Callback() noexcept { Reset(); }

  Callback(const Callback &) = delete;
  Callback &operator=(const Callback &) = delete;

  Callback(Callback &&other) noexcept { MoveFrom(other); }

  Callback &operator=(Callback &&other) noexcept {
    if (this != &other) {
      Reset();
      MoveFrom(other);
    }
    return *this;
  }

  template <typename Fn,
            typename Decayed = typename std::decay<Fn>::type,
            typename std::enable_if<!std::is_same<Decayed, Callback>::value,
                                    int>::type = 0>
  Callback(Fn &&fn) noexcept {
    Assign(std::forward<Fn>(fn));
  }

  bool valid() const noexcept { return invoke_ != nullptr; }
  explicit operator bool() const noexcept { return valid(); }

  Ret operator()(Args... args) const {
    return invoke_(const_cast<void *>(Ptr()), std::forward<Args>(args)...);
  }

  void Reset() noexcept {
    if (destroy_) {
      destroy_(Ptr(), is_heap_);
    }
    invoke_ = nullptr;
    destroy_ = nullptr;
    move_ = nullptr;
    heap_ptr_ = nullptr;
    is_heap_ = false;
  }

 private:
  void *Ptr() noexcept { return is_heap_ ? heap_ptr_ : static_cast<void *>(sbo_); }
  const void *Ptr() const noexcept {
    return is_heap_ ? heap_ptr_ : static_cast<const void *>(sbo_);
  }

  template <typename Fn>
  void Assign(Fn &&fn) noexcept {
    using Decayed = typename std::decay<Fn>::type;
    constexpr bool kFitsSbo =
        (sizeof(Decayed) <= kSboBytes) &&
        (alignof(Decayed) <= alignof(::max_align_t));
    if (kFitsSbo) {
      ::new (static_cast<void *>(sbo_)) Decayed(std::forward<Fn>(fn));
      is_heap_ = false;
      heap_ptr_ = nullptr;
    } else {
      Decayed *p = pal::New<Decayed>(std::forward<Fn>(fn));
      if (!p) {
        return;
      }
      is_heap_ = true;
      heap_ptr_ = p;
    }
    invoke_ = &InvokeImpl<Decayed>;
    destroy_ = &DestroyImpl<Decayed>;
    move_ = &MoveImpl<Decayed>;
  }

  void MoveFrom(Callback &other) noexcept {
    if (!other.invoke_) return;
    invoke_ = other.invoke_;
    destroy_ = other.destroy_;
    move_ = other.move_;
    is_heap_ = other.is_heap_;
    if (other.is_heap_) {
      heap_ptr_ = other.heap_ptr_;
      other.heap_ptr_ = nullptr;
    } else {
      other.move_(static_cast<void *>(sbo_), static_cast<void *>(other.sbo_));
      other.destroy_(static_cast<void *>(other.sbo_), false);
    }
    other.invoke_ = nullptr;
    other.destroy_ = nullptr;
    other.move_ = nullptr;
    other.is_heap_ = false;
  }

  template <typename Decayed>
  static Ret InvokeImpl(void *obj, Args... args) {
    return (*static_cast<Decayed *>(obj))(std::forward<Args>(args)...);
  }

  template <typename Decayed>
  static void DestroyImpl(void *obj, bool is_heap) noexcept {
    auto *p = static_cast<Decayed *>(obj);
    if (is_heap) {
      pal::Delete(p);
    } else {
      p->~Decayed();
    }
  }

  template <typename Decayed>
  static void MoveImpl(void *dst, void *src) noexcept {
    ::new (dst) Decayed(static_cast<Decayed &&>(*static_cast<Decayed *>(src)));
  }

  using InvokeFn = Ret (*)(void *, Args...);
  using DestroyFn = void (*)(void *, bool);
  using MoveFn = void (*)(void *, void *);

  alignas(::max_align_t) uint8_t sbo_[kSboBytes]{};
  void *heap_ptr_{nullptr};
  InvokeFn invoke_{nullptr};
  DestroyFn destroy_{nullptr};
  MoveFn move_{nullptr};
  bool is_heap_{false};
};

// SFINAE dispatch helpers supporting both 1-arg and 2-arg data callbacks.
template <typename Fn, typename T>
auto InvokeTypedCbImpl(Fn &fn, const T &msg, const SampleMeta &meta, int)
    -> decltype(fn(msg, meta), void()) {
  fn(msg, meta);
}

template <typename Fn, typename T>
void InvokeTypedCbImpl(Fn &fn, const T &msg, const SampleMeta & /*meta*/,
                       long) {
  fn(msg);
}

template <typename Fn>
auto InvokeBytesCbImpl(Fn &fn, BytesView &view, int)
    -> decltype(fn(view, view.meta()), void()) {
  fn(view, view.meta());
}

template <typename Fn>
void InvokeBytesCbImpl(Fn &fn, BytesView &view, long) {
  fn(static_cast<BytesView &&>(view));
}

template <typename T, typename Fn>
struct TypedSubDispatch {
  Subscriber<T> *sub;
  Fn fn;

  int operator()() {
    T msg{};
    SampleMeta meta{};
    if (sub->TryTake(&msg, &meta) != UMX_OK) {
      return 0;
    }
    InvokeTypedCbImpl(fn, msg, meta, 0);
    return 1;
  }
};

template <typename Fn>
struct BytesSubDispatch {
  BytesSubscriber *sub;
  Fn fn;

  int operator()() {
    BytesView view;
    if (sub->TryTakeView(&view) != UMX_OK) {
      return 0;
    }
    InvokeBytesCbImpl(fn, view, 0);
    return 1;
  }
};

template <typename Fn>
struct RawSubDispatch {
  RawSubscriber *sub;
  Fn fn;

  int operator()() {
    if (!sub->HasData()) {
      return 0;
    }
    fn(*sub);
    return 2;  // Invoke once per tick; user controls consumption.
  }
};

// SFINAE dispatch helpers for EventLoop::OnGroupData / OnGroupRawData.
template <typename Fn, typename T>
auto InvokeGroupTypedCbImpl(Fn &fn, const char *key, const T &msg,
                            const SampleMeta &meta, int)
    -> decltype(fn(key, msg, meta), void()) {
  fn(key, msg, meta);
}

template <typename Fn, typename T>
void InvokeGroupTypedCbImpl(Fn &fn, const char *key, const T &msg,
                            const SampleMeta & /*meta*/, long) {
  fn(key, msg);
}

template <typename Fn>
auto InvokeGroupBytesCbImpl(Fn &fn, const char *key, BytesView &view, int)
    -> decltype(fn(key, view, view.meta()), void()) {
  fn(key, view, view.meta());
}

template <typename Fn>
void InvokeGroupBytesCbImpl(Fn &fn, const char *key, BytesView &view, long) {
  fn(key, static_cast<BytesView &&>(view));
}

template <typename Fn>
auto InvokeGroupRawCbImpl(Fn &fn, const char * /*topic*/, RawSubscriber &sub,
                          int) -> decltype(fn(sub.Info(), sub), void()) {
  const TopicInfo info = sub.Info();
  fn(info, sub);
}

template <typename Fn>
void InvokeGroupRawCbImpl(Fn &fn, const char *topic, RawSubscriber &sub, long) {
  fn(topic, sub);
}

template <typename Obj>
void DestroyPalObject(void *p) {
  pal::Delete(static_cast<Obj *>(p));
}

struct GroupMemberAttach {
  void *owned_sub{nullptr};
  void (*destroy_sub)(void *){nullptr};
  WaitChannelItem wait_item{};
  Callback<int()> dispatch{};
};

using GroupAttachCb = Callback<bool(const TopicInfo &, const char *,
                                    const char *, GroupMemberAttach *)>;

template <typename T, typename Fn>
struct GroupTypedMemberDispatch {
  Subscriber<T> *sub;
  const char *key;
  Fn *fn;

  int operator()() {
    T msg{};
    SampleMeta meta{};
    if (sub->TryTake(&msg, &meta) != UMX_OK) {
      return 0;
    }
    InvokeGroupTypedCbImpl(*fn, key, msg, meta, 0);
    return 1;
  }
};

template <typename Fn>
struct GroupBytesMemberDispatch {
  RawSubscriber *sub;
  const char *key;
  Fn *fn;

  int operator()() {
    BytesView view;
    if (sub->TryTakeView(&view) != UMX_OK) {
      return 0;
    }
    InvokeGroupBytesCbImpl(*fn, key, view, 0);
    return 1;
  }
};

template <typename Fn>
struct GroupRawMemberDispatch {
  RawSubscriber *sub;
  const char *topic;
  Fn *fn;

  int operator()() {
    if (!sub->HasData()) {
      return 0;
    }
    InvokeGroupRawCbImpl(*fn, topic, *sub, 0);
    return 2;
  }
};

template <typename T, typename Fn>
struct GroupTypedAttacher {
  Node *node;
  uint32_t expected_hash;
  ConsumePolicy policy;
  uint64_t max_age_ns;
  Fn *fn;

  bool operator()(const TopicInfo &info, const char * /*full_topic*/,
                  const char *key, GroupMemberAttach *out) const {
    if (info.mode != ChannelMode::kInline || info.payload_size != sizeof(T)) {
      return false;
    }
    if (expected_hash != 0u && info.type_hash != expected_hash) {
      return false;
    }
    TopicQos q{};
    q.queue_depth = info.queue_depth;
    q.overflow = info.overflow;
    q.durability = info.durability;
    q.scope = info.scope;
    q.encoding = info.encoding;

    Topic<T> concrete(info.topic, q,
                      expected_hash != 0u ? expected_hash : info.type_hash);
    Subscriber<T> sub = node->Subscribe(concrete, policy);
    if (!sub) return false;
    if (max_age_ns > 0u) sub.SetMaxAgeNs(max_age_ns);

    auto *owned = pal::New<Subscriber<T>>(static_cast<Subscriber<T> &&>(sub));
    if (!owned) return false;

    out->owned_sub = owned;
    out->destroy_sub = &DestroyPalObject<Subscriber<T>>;
    out->wait_item = owned->MakeWaitItem();
    out->dispatch = Callback<int()>(
        GroupTypedMemberDispatch<T, Fn>{owned, key, fn});
    return out->dispatch.valid();
  }
};

template <typename Fn>
struct GroupBytesAttacher {
  Node *node;
  uint32_t expected_hash;
  ConsumePolicy policy;
  uint64_t max_age_ns;
  Fn *fn;

  bool operator()(const TopicInfo &info, const char * /*full_topic*/,
                  const char *key, GroupMemberAttach *out) const {
    if (info.mode != ChannelMode::kZeroCopy) {
      return false;
    }
    if (expected_hash != 0u && info.type_hash != expected_hash) {
      return false;
    }
    RawSubscriber sub = node->SubscribeRaw(info.topic, policy);
    if (!sub) return false;
    if (max_age_ns > 0u) sub.SetMaxAgeNs(max_age_ns);

    auto *owned = pal::New<RawSubscriber>(static_cast<RawSubscriber &&>(sub));
    if (!owned) return false;

    out->owned_sub = owned;
    out->destroy_sub = &DestroyPalObject<RawSubscriber>;
    out->wait_item = owned->MakeWaitItem();
    out->dispatch = Callback<int()>(GroupBytesMemberDispatch<Fn>{owned, key, fn});
    return out->dispatch.valid();
  }
};

template <typename Fn>
struct GroupRawAttacher {
  Node *node;
  ConsumePolicy policy;
  uint64_t max_age_ns;
  bool exportable_only;
  Fn *fn;

  bool operator()(const TopicInfo &info, const char *full_topic,
                  const char * /*key*/, GroupMemberAttach *out) const {
    if (exportable_only && info.scope != Scope::kExportable) {
      return false;
    }
    RawSubscriber sub = node->SubscribeRaw(info.topic, policy);
    if (!sub) return false;
    if (max_age_ns > 0u) sub.SetMaxAgeNs(max_age_ns);

    auto *owned = pal::New<RawSubscriber>(static_cast<RawSubscriber &&>(sub));
    if (!owned) return false;

    out->owned_sub = owned;
    out->destroy_sub = &DestroyPalObject<RawSubscriber>;
    out->wait_item = owned->MakeWaitItem();
    out->dispatch =
        Callback<int()>(GroupRawMemberDispatch<Fn>{owned, full_topic, fn});
    return out->dispatch.valid();
  }
};

}  // namespace detail

// ============================================================================
// EventLoop (Three-in-One Zero-Thread Dispatcher)
// ============================================================================

class EventLoop {
 public:
  EventLoop() noexcept;
  ~EventLoop() noexcept;

  EventLoop(const EventLoop &) = delete;
  EventLoop(EventLoop &&) = delete;
  EventLoop &operator=(const EventLoop &) = delete;
  EventLoop &operator=(EventLoop &&) = delete;

  /// Bound per-channel drain count per RunOnce() tick (default 16) to guarantee
  /// fairness between high-rate streams and timers/watchdogs.
  void SetMaxDrainPerTick(uint32_t max_drain) noexcept;

  // ---- 1. Notification: OnData ----

  template <typename T, typename Fn>
  EventHandle OnData(Subscriber<T> &sub, Fn &&on_data) noexcept {
    if (!sub.valid()) return EventHandle{};
    using Decayed = typename std::decay<Fn>::type;
    detail::Callback<int()> dispatch(
        detail::TypedSubDispatch<T, Decayed>{&sub, std::forward<Fn>(on_data)});
    return AddWatcher(sub.MakeWaitItem(), std::move(dispatch), 0u,
                      detail::Callback<void()>{});
  }

  template <typename Fn>
  EventHandle OnData(BytesSubscriber &sub, Fn &&on_data) noexcept {
    if (!sub.valid()) return EventHandle{};
    using Decayed = typename std::decay<Fn>::type;
    detail::Callback<int()> dispatch(
        detail::BytesSubDispatch<Decayed>{&sub, std::forward<Fn>(on_data)});
    return AddWatcher(sub.MakeWaitItem(), std::move(dispatch), 0u,
                      detail::Callback<void()>{});
  }

  template <typename Fn>
  EventHandle OnData(RawSubscriber &sub, Fn &&on_data) noexcept {
    if (!sub.valid()) return EventHandle{};
    using Decayed = typename std::decay<Fn>::type;
    detail::Callback<int()> dispatch(
        detail::RawSubDispatch<Decayed>{&sub, std::forward<Fn>(on_data)});
    return AddWatcher(sub.MakeWaitItem(), std::move(dispatch), 0u,
                      detail::Callback<void()>{});
  }

  // ---- 2. Deadline Watchdog: OnDataWithDeadline ----

  template <typename T, typename DataFn, typename TimeoutFn>
  EventHandle OnDataWithDeadline(Subscriber<T> &sub, uint64_t deadline_ns,
                                 DataFn &&on_data,
                                 TimeoutFn &&on_timeout) noexcept {
    if (!sub.valid() || deadline_ns == 0u) return EventHandle{};
    using DecayedData = typename std::decay<DataFn>::type;
    detail::Callback<int()> dispatch(detail::TypedSubDispatch<T, DecayedData>{
        &sub, std::forward<DataFn>(on_data)});
    detail::Callback<void()> timeout_cb(std::forward<TimeoutFn>(on_timeout));
    return AddWatcher(sub.MakeWaitItem(), std::move(dispatch), deadline_ns,
                      std::move(timeout_cb));
  }

  template <typename DataFn, typename TimeoutFn>
  EventHandle OnDataWithDeadline(BytesSubscriber &sub, uint64_t deadline_ns,
                                 DataFn &&on_data,
                                 TimeoutFn &&on_timeout) noexcept {
    if (!sub.valid() || deadline_ns == 0u) return EventHandle{};
    using DecayedData = typename std::decay<DataFn>::type;
    detail::Callback<int()> dispatch(detail::BytesSubDispatch<DecayedData>{
        &sub, std::forward<DataFn>(on_data)});
    detail::Callback<void()> timeout_cb(std::forward<TimeoutFn>(on_timeout));
    return AddWatcher(sub.MakeWaitItem(), std::move(dispatch), deadline_ns,
                      std::move(timeout_cb));
  }

  template <typename DataFn, typename TimeoutFn>
  EventHandle OnDataWithDeadline(RawSubscriber &sub, uint64_t deadline_ns,
                                 DataFn &&on_data,
                                 TimeoutFn &&on_timeout) noexcept {
    if (!sub.valid() || deadline_ns == 0u) return EventHandle{};
    using DecayedData = typename std::decay<DataFn>::type;
    detail::Callback<int()> dispatch(detail::RawSubDispatch<DecayedData>{
        &sub, std::forward<DataFn>(on_data)});
    detail::Callback<void()> timeout_cb(std::forward<TimeoutFn>(on_timeout));
    return AddWatcher(sub.MakeWaitItem(), std::move(dispatch), deadline_ns,
                      std::move(timeout_cb));
  }

  // ---- 3. Phase-Aligned Interval Timer: AddPeriodic ----

  template <typename Fn>
  EventHandle AddPeriodic(uint64_t period_ns, Fn &&on_tick) noexcept {
    if (period_ns == 0u) return EventHandle{};
    detail::Callback<void()> cb(std::forward<Fn>(on_tick));
    return AddTimer(period_ns, std::move(cb));
  }

  // ---- 4. Dynamic Hot-Discovery Group Subscription: OnGroupData ----

  /// Dynamically discover and aggregate all sub-topics under `group.prefix`.
  /// Immediately attaches currently existing members and rescans every
  /// `opts.poll_interval_ns` on the EventLoop thread (zero background threads).
  /// Callback receives `(const char *key, const T &msg)` or
  /// `(const char *key, const T &msg, const SampleMeta &meta)`.
  template <typename T, typename Fn>
  EventHandle OnGroupData(
      Node &node, const TopicGroup<T> &group, Fn &&on_data,
      const GroupWatchOptions &opts = GroupWatchOptions{}) noexcept {
    if (!node.valid() || !group.prefix) return EventHandle{};
    using Decayed = typename std::decay<Fn>::type;
    auto *cb_storage = pal::New<Decayed>(std::forward<Fn>(on_data));
    if (!cb_storage) return EventHandle{};
    detail::GroupAttachCb attach(detail::GroupTypedAttacher<T, Decayed>{
        &node, group.type_hash, opts.policy, opts.max_age_ns, cb_storage});
    return AddGroup(&node, group.prefix, opts.poll_interval_ns,
                    std::move(attach), cb_storage,
                    &detail::DestroyPalObject<Decayed>);
  }

  /// Dynamically discover and aggregate variable-length zero-copy sub-topics
  /// under `group.prefix`. Callback receives `(const char *key, const BytesView &)`
  /// (or `BytesView &&`, or 3-arg with `const SampleMeta &`).
  template <typename Fn>
  EventHandle OnGroupData(
      Node &node, const BytesTopicGroup &group, Fn &&on_data,
      const GroupWatchOptions &opts = GroupWatchOptions{}) noexcept {
    if (!node.valid() || !group.prefix) return EventHandle{};
    using Decayed = typename std::decay<Fn>::type;
    auto *cb_storage = pal::New<Decayed>(std::forward<Fn>(on_data));
    if (!cb_storage) return EventHandle{};
    detail::GroupAttachCb attach(detail::GroupBytesAttacher<Decayed>{
        &node, group.type_hash, opts.policy, opts.max_age_ns, cb_storage});
    return AddGroup(&node, group.prefix, opts.poll_interval_ns,
                    std::move(attach), cb_storage,
                    &detail::DestroyPalObject<Decayed>);
  }

  /// Dynamically discover and aggregate type-erased Raw topics under `prefix`
  /// (nullptr or "/" matches all topics in `node`'s domain).
  /// Callback receives `(const char *topic, RawSubscriber &)` or
  /// `(const TopicInfo &, RawSubscriber &)`.
  template <typename Fn>
  EventHandle OnGroupRawData(
      Node &node, const char *prefix, Fn &&on_data,
      const GroupWatchOptions &opts = GroupWatchOptions{},
      bool exportable_only = false) noexcept {
    if (!node.valid()) return EventHandle{};
    using Decayed = typename std::decay<Fn>::type;
    auto *cb_storage = pal::New<Decayed>(std::forward<Fn>(on_data));
    if (!cb_storage) return EventHandle{};
    detail::GroupAttachCb attach(detail::GroupRawAttacher<Decayed>{
        &node, opts.policy, opts.max_age_ns, exportable_only, cb_storage});
    return AddGroup(&node, prefix ? prefix : "/", opts.poll_interval_ns,
                    std::move(attach), cb_storage,
                    &detail::DestroyPalObject<Decayed>);
  }

  /// Remove a previously registered watcher or periodic timer.
  /// Safe to call both from inside a callback (deferred deletion, zero deadlock)
  /// and from an external thread while Run() is executing (synchronously waits
  /// until any in-flight callback or kernel wait referencing this entry finishes).
  bool Remove(EventHandle handle) noexcept;

  /// Execute one scheduling iteration:
  ///   - `timeout_ns < 0`: block until >= 1 event fires, Stop(), or EINTR
  ///   - `timeout_ns == 0`: non-blocking poll (MCU/RTOS superloop friendly)
  ///   - `timeout_ns > 0`: wait up to `timeout_ns` nanoseconds
  /// Returns UMX_OK if >= 1 event dispatched, UMX_ERR_TIMEOUT, or UMX_ERR_CANCELED.
  umx_err RunOnce(int64_t timeout_ns = -1,
                  size_t *dispatched_out = nullptr) noexcept;

  /// Run continuously until Stop() is called or interrupted by a signal (EINTR).
  umx_err Run() noexcept;

  /// Thread-safe wakeup and stop request. Immediately unblocks Run()/RunOnce().
  void Stop() noexcept;

  /// Clear a prior Stop() request before calling Run() again.
  void ResetStop() noexcept;

  bool stop_requested() const noexcept {
    return stop_requested_.load(std::memory_order_acquire);
  }

 private:
  struct WatcherEntry;
  struct TimerEntry;
  struct GroupMember;
  struct GroupEntry;

  static bool WakeupPred(void *ctx) noexcept;

  void SignalWakeup() noexcept;
  EventHandle AddWatcher(const WaitChannelItem &item,
                         detail::Callback<int()> &&dispatch,
                         uint64_t deadline_ns,
                         detail::Callback<void()> &&on_timeout) noexcept;
  EventHandle AddTimer(uint64_t period_ns,
                       detail::Callback<void()> &&on_tick) noexcept;
  EventHandle AddGroup(Node *node, const char *prefix,
                       uint64_t poll_interval_ns,
                       detail::GroupAttachCb &&attach_cb, void *user_cb_ptr,
                       void (*destroy_user_cb)(void *)) noexcept;
  void ScanGroup(GroupEntry *group) noexcept;
  void DestroyGroup(GroupEntry *group, bool already_removed_children) noexcept;
  void CleanupPendingGroups() noexcept;
  void UnlinkWatcherLocked(WatcherEntry *target) noexcept;
  void UnlinkTimerLocked(TimerEntry *target) noexcept;
  void UnlinkGroupLocked(GroupEntry *target) noexcept;
  size_t DispatchWatchers(uint32_t round_epoch) noexcept;
  size_t DispatchTimers(uint32_t round_epoch) noexcept;

  alignas(128) ChannelHotHeader wakeup_hot_{};
  std::atomic<uint32_t> wakeup_gen_{0u};
  uint32_t seen_wakeup_gen_{0u};
  std::atomic<bool> stop_requested_{false};

  pal::Mutex mu_{};
  pal::CondVar cv_{};
  uint64_t loop_thread_id_{0u};
  bool in_wait_{false};
  uint32_t wait_epoch_{0u};
  uint32_t next_handle_id_{1u};
  uint32_t dispatch_epoch_{0u};
  uint32_t max_drain_per_tick_{16u};
  size_t watcher_count_{0u};
  WatcherEntry *watchers_head_{nullptr};
  TimerEntry *timers_head_{nullptr};
  GroupEntry *groups_head_{nullptr};
};

// ============================================================================
// AsyncDispatcher (Optional Explicit Single-Thread Background EventLoop)
// ============================================================================

struct AsyncDispatcherOptions {
  size_t stack_bytes{0u};    ///< 0 => platform default; set e.g. 2048-4096 on RTOS
  void *stack_buf{nullptr};  ///< Optional caller-provided static stack buffer (RTOS)
  int priority{0};           ///< 0 => default priority; >0 => RTOS/POSIX priority
  const char *name{nullptr}; ///< Optional worker thread name (max 15 chars)
};

class AsyncDispatcher {
 public:
  AsyncDispatcher() noexcept = default;
  ~AsyncDispatcher() noexcept { Stop(); }

  AsyncDispatcher(const AsyncDispatcher &) = delete;
  AsyncDispatcher(AsyncDispatcher &&) = delete;
  AsyncDispatcher &operator=(const AsyncDispatcher &) = delete;
  AsyncDispatcher &operator=(AsyncDispatcher &&) = delete;

  /// Explicitly start the single worker thread driving the internal EventLoop.
  umx_err Start(
      const AsyncDispatcherOptions &opts = AsyncDispatcherOptions{}) noexcept;

  /// Stop the EventLoop and join the worker thread (idempotent).
  void Stop() noexcept;

  bool running() const noexcept {
    return running_.load(std::memory_order_acquire);
  }

  EventLoop &loop() noexcept { return loop_; }
  const EventLoop &loop() const noexcept { return loop_; }

  template <typename T, typename Fn>
  EventHandle OnData(Subscriber<T> &sub, Fn &&on_data) noexcept {
    return loop_.OnData(sub, std::forward<Fn>(on_data));
  }

  template <typename Fn>
  EventHandle OnData(BytesSubscriber &sub, Fn &&on_data) noexcept {
    return loop_.OnData(sub, std::forward<Fn>(on_data));
  }

  template <typename Fn>
  EventHandle OnData(RawSubscriber &sub, Fn &&on_data) noexcept {
    return loop_.OnData(sub, std::forward<Fn>(on_data));
  }

  template <typename T, typename DataFn, typename TimeoutFn>
  EventHandle OnDataWithDeadline(Subscriber<T> &sub, uint64_t deadline_ns,
                                 DataFn &&on_data,
                                 TimeoutFn &&on_timeout) noexcept {
    return loop_.OnDataWithDeadline(sub, deadline_ns,
                                    std::forward<DataFn>(on_data),
                                    std::forward<TimeoutFn>(on_timeout));
  }

  template <typename DataFn, typename TimeoutFn>
  EventHandle OnDataWithDeadline(BytesSubscriber &sub, uint64_t deadline_ns,
                                 DataFn &&on_data,
                                 TimeoutFn &&on_timeout) noexcept {
    return loop_.OnDataWithDeadline(sub, deadline_ns,
                                    std::forward<DataFn>(on_data),
                                    std::forward<TimeoutFn>(on_timeout));
  }

  template <typename Fn>
  EventHandle AddPeriodic(uint64_t period_ns, Fn &&on_tick) noexcept {
    return loop_.AddPeriodic(period_ns, std::forward<Fn>(on_tick));
  }

  template <typename T, typename Fn>
  EventHandle OnGroupData(
      Node &node, const TopicGroup<T> &group, Fn &&on_data,
      const GroupWatchOptions &opts = GroupWatchOptions{}) noexcept {
    return loop_.OnGroupData(node, group, std::forward<Fn>(on_data), opts);
  }

  template <typename Fn>
  EventHandle OnGroupData(
      Node &node, const BytesTopicGroup &group, Fn &&on_data,
      const GroupWatchOptions &opts = GroupWatchOptions{}) noexcept {
    return loop_.OnGroupData(node, group, std::forward<Fn>(on_data), opts);
  }

  template <typename Fn>
  EventHandle OnGroupRawData(
      Node &node, const char *prefix, Fn &&on_data,
      const GroupWatchOptions &opts = GroupWatchOptions{},
      bool exportable_only = false) noexcept {
    return loop_.OnGroupRawData(node, prefix, std::forward<Fn>(on_data), opts,
                                exportable_only);
  }

  bool Remove(EventHandle handle) noexcept { return loop_.Remove(handle); }

 private:
  static void WorkerEntry(void *ctx) noexcept;

  EventLoop loop_{};
  pal::Thread thread_{};
  pal::Mutex state_mu_{};
  std::atomic<bool> running_{false};
};

}  // namespace umx
