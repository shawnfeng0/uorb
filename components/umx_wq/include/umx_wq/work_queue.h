/**
 * @file work_queue.h
 * Lightweight, strictly zero-heap intrusive WorkQueue for RTOS tiered shared
 * scheduling (REQ-API-16).
 *
 * Depends ONLY on `umx_pal` (zero STL containers, zero heap, -fno-exceptions
 * -fno-rtti, C++14/C++17 dual compatible).
 *
 * Designed so 2-4 priority-tiered WorkQueues (e.g. High / Normal / Low) can
 * serve all UMX subscriptions, ISR bottom-halves, peripheral drivers, and
 * delayed timers without giving each module its own multi-KB thread stack.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <atomic>

#include <umx_pal/pal.h>

namespace umx {
namespace wq {

using WorkFn = void (*)(void *ctx);

class WorkQueue;

/// Intrusive, strictly zero-heap work item with coalescing deduplication.
/// Must outlive its registration (call `CancelAndWait()` before destruction if
/// it may still be scheduled or running).
class WorkItem {
 public:
  WorkItem() noexcept = default;
  WorkItem(WorkFn fn, void *ctx) noexcept : fn_(fn), ctx_(ctx) {}
  ~WorkItem() noexcept { CancelAndWait(); }

  WorkItem(const WorkItem &) = delete;
  WorkItem &operator=(const WorkItem &) = delete;

  void SetCallback(WorkFn fn, void *ctx) noexcept {
    fn_ = fn;
    ctx_ = ctx;
  }

  /// Bind this item to a target `WorkQueue` (must be idle).
  bool Bind(WorkQueue &queue) noexcept;

  /// Schedule immediate execution on the bound queue (O(1) coalesced if already queued).
  bool ScheduleNow() noexcept;

  /// Schedule execution after `delay_ns` nanoseconds (monotonic clock).
  bool ScheduleDelayed(uint64_t delay_ns) noexcept;

  /// Schedule execution at monotonic timestamp `deadline_ns`.
  bool ScheduleAt(uint64_t deadline_ns) noexcept;

  /// Non-blocking cancel of any pending queued/delayed run.
  /// Returns true if a pending execution was canceled.
  bool Cancel() noexcept;

  /// Cancel any pending run AND wait if the callback is currently executing on
  /// another thread (safe to call from inside the callback itself — won't deadlock).
  void CancelAndWait() noexcept;

  bool is_bound() const noexcept {
    return queue_.load(std::memory_order_acquire) != nullptr;
  }

 private:
  friend class WorkQueue;

  enum class State : uint8_t {
    kIdle = 0,
    kQueued = 1,
    kDelayed = 2,
    kRunning = 3,
    kRunningRescheduled = 4,
    kRunningDelayed = 5,
  };

  WorkFn fn_{nullptr};
  void *ctx_{nullptr};
  std::atomic<WorkQueue *> queue_{nullptr};
  State state_{State::kIdle};
  uint64_t deadline_ns_{0u};
  WorkItem *prev_{nullptr};
  WorkItem *next_{nullptr};
};

struct WorkQueueOptions {
  size_t stack_bytes{0u};    ///< 0 => platform default; e.g. 2048-4096 on RTOS
  void *stack_buf{nullptr};  ///< Optional caller-provided static stack buffer
  int priority{0};           ///< 0 => default; >0 => RTOS/POSIX thread priority
  const char *name{nullptr}; ///< Optional thread name (max 15 chars)
};

/// Single-thread (or manually-driven) priority WorkQueue with zero heap allocation.
class WorkQueue {
 public:
  WorkQueue() noexcept = default;
  ~WorkQueue() noexcept { Stop(); }

  WorkQueue(const WorkQueue &) = delete;
  WorkQueue &operator=(const WorkQueue &) = delete;

  /// Spawn the dedicated worker thread with optional priority/name/static stack.
  bool Start(const WorkQueueOptions &opts = WorkQueueOptions{}) noexcept;

  /// Request graceful stop, wake worker thread, and join it (idempotent).
  void Stop() noexcept;

  bool running() const noexcept {
    return running_.load(std::memory_order_acquire);
  }

  /// Manually execute up to one ready or due delayed item (for zero-thread
  /// superloops or deterministic tests). `timeout_ns < 0` blocks until stop/work;
  /// `timeout_ns == 0` polls non-blocking. Returns true if an item ran.
  bool RunOnce(int64_t timeout_ns = 0) noexcept;

  bool ScheduleNow(WorkItem &item) noexcept;
  bool ScheduleDelayed(WorkItem &item, uint64_t delay_ns) noexcept;
  bool ScheduleAt(WorkItem &item, uint64_t deadline_ns) noexcept;
  bool Cancel(WorkItem &item) noexcept;
  void CancelAndWait(WorkItem &item) noexcept;

  uint32_t pending_ready() const noexcept {
    return ready_count_.load(std::memory_order_acquire);
  }
  uint32_t pending_delayed() const noexcept {
    return delayed_count_.load(std::memory_order_acquire);
  }
  uint32_t executed_count() const noexcept {
    return executed_count_.load(std::memory_order_acquire);
  }

 private:
  friend class WorkItem;

  static void WorkerEntry(void *ctx) noexcept;
  void WorkerLoop() noexcept;

  void PushReadyLocked(WorkItem *item) noexcept;
  WorkItem *PopReadyLocked() noexcept;
  void UnlinkReadyLocked(WorkItem *item) noexcept;

  void InsertDelayedLocked(WorkItem *item, uint64_t deadline_ns) noexcept;
  void UnlinkDelayedLocked(WorkItem *item) noexcept;
  void PromoteDueDelayedLocked(uint64_t now_ns) noexcept;

  pal::Mutex mu_{};
  pal::CondVar cv_{};
  pal::CondVar done_cv_{};
  pal::Thread thread_{};
  std::atomic<bool> stop_requested_{false};
  std::atomic<bool> running_{false};
  uint64_t worker_tid_{0u};

  WorkItem *ready_head_{nullptr};
  WorkItem *ready_tail_{nullptr};
  WorkItem *delayed_head_{nullptr};

  std::atomic<uint32_t> ready_count_{0u};
  std::atomic<uint32_t> delayed_count_{0u};
  std::atomic<uint32_t> executed_count_{0u};
};

}  // namespace wq
}  // namespace umx
