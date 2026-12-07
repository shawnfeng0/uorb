/**
 * @file sub_work_item.h
 * Thin header-only adapter binding UMX subscriptions onto a shared `WorkQueue`
 * (REQ-API-16).
 *
 * Callbacks ALWAYS execute on the target `WorkQueue` priority thread — NEVER on
 * the publisher's stack — and automatically coalesce bursts while capping
 * per-turn drain to preserve fairness across shared modules.
 */

#pragma once

#include <stdint.h>

#include <umx/node.h>
#include <umx_wq/work_queue.h>

namespace umx {
namespace wq {

/// Zero-heap WorkItem adapter draining a typed `umx::Subscriber<T>` on a WorkQueue.
template <typename T, uint32_t kMaxBurst = 8u>
class TypedSubWorkItem {
 public:
  using CallbackFn = void (*)(const T &msg, const SampleMeta &meta, void *ctx);

  TypedSubWorkItem() noexcept = default;
  ~TypedSubWorkItem() noexcept { CancelAndWait(); }

  TypedSubWorkItem(const TypedSubWorkItem &) = delete;
  TypedSubWorkItem &operator=(const TypedSubWorkItem &) = delete;

  bool Init(WorkQueue &queue, Subscriber<T> &sub, CallbackFn cb,
            void *ctx = nullptr) noexcept {
    if (!cb) return false;
    sub_ = &sub;
    cb_ = cb;
    ctx_ = ctx;
    item_.SetCallback(&TypedSubWorkItem::RunTrampoline, this);
    return item_.Bind(queue);
  }

  /// O(1) coalesced wakeup trigger (call after Publish or from an EventLoop/ISR).
  bool Notify() noexcept { return item_.ScheduleNow(); }

  bool Cancel() noexcept { return item_.Cancel(); }
  void CancelAndWait() noexcept { item_.CancelAndWait(); }

  WorkItem &work_item() noexcept { return item_; }

 private:
  static void RunTrampoline(void *raw) noexcept {
    auto *self = static_cast<TypedSubWorkItem *>(raw);
    if (!self || !self->sub_ || !self->cb_) return;
    T msg{};
    SampleMeta meta{};
    for (uint32_t i = 0u; i < kMaxBurst; ++i) {
      if (self->sub_->TryTake(&msg, &meta) != UMX_OK) {
        return;
      }
      self->cb_(msg, meta, self->ctx_);
    }
    if (self->sub_->HasData()) {
      (void)self->item_.ScheduleNow();
    }
  }

  Subscriber<T> *sub_{nullptr};
  CallbackFn cb_{nullptr};
  void *ctx_{nullptr};
  WorkItem item_{};
};

/// Zero-heap WorkItem adapter draining a `umx::BytesSubscriber` (zero-copy view).
template <uint32_t kMaxBurst = 8u>
class BytesSubWorkItem {
 public:
  using CallbackFn = void (*)(BytesView &view, void *ctx);

  BytesSubWorkItem() noexcept = default;
  ~BytesSubWorkItem() noexcept { CancelAndWait(); }

  BytesSubWorkItem(const BytesSubWorkItem &) = delete;
  BytesSubWorkItem &operator=(const BytesSubWorkItem &) = delete;

  bool Init(WorkQueue &queue, BytesSubscriber &sub, CallbackFn cb,
            void *ctx = nullptr) noexcept {
    if (!cb) return false;
    sub_ = &sub;
    cb_ = cb;
    ctx_ = ctx;
    item_.SetCallback(&BytesSubWorkItem::RunTrampoline, this);
    return item_.Bind(queue);
  }

  bool Notify() noexcept { return item_.ScheduleNow(); }
  bool Cancel() noexcept { return item_.Cancel(); }
  void CancelAndWait() noexcept { item_.CancelAndWait(); }

 private:
  static void RunTrampoline(void *raw) noexcept {
    auto *self = static_cast<BytesSubWorkItem *>(raw);
    if (!self || !self->sub_ || !self->cb_) return;
    for (uint32_t i = 0u; i < kMaxBurst; ++i) {
      BytesView view;
      if (self->sub_->TryTakeView(&view) != UMX_OK) {
        return;
      }
      self->cb_(view, self->ctx_);
    }
    if (self->sub_->HasData()) {
      (void)self->item_.ScheduleNow();
    }
  }

  BytesSubscriber *sub_{nullptr};
  CallbackFn cb_{nullptr};
  void *ctx_{nullptr};
  WorkItem item_{};
};

}  // namespace wq
}  // namespace umx
