#include <umx_wq/work_queue.h>

namespace umx {
namespace wq {

namespace {

inline uint64_t AddSaturated(uint64_t a, uint64_t b) noexcept {
  return (UINT64_MAX - a < b) ? UINT64_MAX : (a + b);
}

}  // namespace

// ============================================================================
// WorkItem convenience wrappers
// ============================================================================

bool WorkItem::Bind(WorkQueue &queue) noexcept {
  WorkQueue *cur = queue_.load(std::memory_order_acquire);
  if (cur != nullptr && cur != &queue) {
    return false;
  }
  queue_.store(&queue, std::memory_order_release);
  return true;
}

bool WorkItem::ScheduleNow() noexcept {
  WorkQueue *q = queue_.load(std::memory_order_acquire);
  return q ? q->ScheduleNow(*this) : false;
}

bool WorkItem::ScheduleDelayed(uint64_t delay_ns) noexcept {
  WorkQueue *q = queue_.load(std::memory_order_acquire);
  return q ? q->ScheduleDelayed(*this, delay_ns) : false;
}

bool WorkItem::ScheduleAt(uint64_t deadline_ns) noexcept {
  WorkQueue *q = queue_.load(std::memory_order_acquire);
  return q ? q->ScheduleAt(*this, deadline_ns) : false;
}

bool WorkItem::Cancel() noexcept {
  WorkQueue *q = queue_.load(std::memory_order_acquire);
  return q ? q->Cancel(*this) : false;
}

void WorkItem::CancelAndWait() noexcept {
  WorkQueue *q = queue_.load(std::memory_order_acquire);
  if (q) {
    q->CancelAndWait(*this);
  }
}

// ============================================================================
// WorkQueue intrusive list helpers (caller holds mu_)
// ============================================================================

void WorkQueue::PushReadyLocked(WorkItem *item) noexcept {
  item->prev_ = ready_tail_;
  item->next_ = nullptr;
  if (ready_tail_) {
    ready_tail_->next_ = item;
  } else {
    ready_head_ = item;
  }
  ready_tail_ = item;
  item->state_ = WorkItem::State::kQueued;
  ready_count_.fetch_add(1u, std::memory_order_release);
}

WorkItem *WorkQueue::PopReadyLocked() noexcept {
  WorkItem *item = ready_head_;
  if (!item) return nullptr;
  ready_head_ = item->next_;
  if (ready_head_) {
    ready_head_->prev_ = nullptr;
  } else {
    ready_tail_ = nullptr;
  }
  item->prev_ = nullptr;
  item->next_ = nullptr;
  ready_count_.fetch_sub(1u, std::memory_order_release);
  return item;
}

void WorkQueue::UnlinkReadyLocked(WorkItem *item) noexcept {
  if (item->prev_) {
    item->prev_->next_ = item->next_;
  } else if (ready_head_ == item) {
    ready_head_ = item->next_;
  }
  if (item->next_) {
    item->next_->prev_ = item->prev_;
  } else if (ready_tail_ == item) {
    ready_tail_ = item->prev_;
  }
  item->prev_ = nullptr;
  item->next_ = nullptr;
  ready_count_.fetch_sub(1u, std::memory_order_release);
}

void WorkQueue::InsertDelayedLocked(WorkItem *item,
                                    uint64_t deadline_ns) noexcept {
  item->deadline_ns_ = deadline_ns;
  WorkItem *prev = nullptr;
  WorkItem *cur = delayed_head_;
  while (cur != nullptr && cur->deadline_ns_ <= deadline_ns) {
    prev = cur;
    cur = cur->next_;
  }
  item->prev_ = prev;
  item->next_ = cur;
  if (prev) {
    prev->next_ = item;
  } else {
    delayed_head_ = item;
  }
  if (cur) {
    cur->prev_ = item;
  }
  item->state_ = WorkItem::State::kDelayed;
  delayed_count_.fetch_add(1u, std::memory_order_release);
}

void WorkQueue::UnlinkDelayedLocked(WorkItem *item) noexcept {
  if (item->prev_) {
    item->prev_->next_ = item->next_;
  } else if (delayed_head_ == item) {
    delayed_head_ = item->next_;
  }
  if (item->next_) {
    item->next_->prev_ = item->prev_;
  }
  item->prev_ = nullptr;
  item->next_ = nullptr;
  delayed_count_.fetch_sub(1u, std::memory_order_release);
}

void WorkQueue::PromoteDueDelayedLocked(uint64_t now_ns) noexcept {
  while (delayed_head_ != nullptr && delayed_head_->deadline_ns_ <= now_ns) {
    WorkItem *due = delayed_head_;
    UnlinkDelayedLocked(due);
    PushReadyLocked(due);
  }
}

// ============================================================================
// WorkQueue public lifecycle & scheduling
// ============================================================================

void WorkQueue::WorkerEntry(void *ctx) noexcept {
  auto *self = static_cast<WorkQueue *>(ctx);
  self->WorkerLoop();
}

bool WorkQueue::Start(const WorkQueueOptions &opts) noexcept {
  if (thread_.joinable()) {
    return false;
  }
  stop_requested_.store(false, std::memory_order_release);
  running_.store(true, std::memory_order_release);

  pal::ThreadOptions topts{};
  topts.stack_bytes = opts.stack_bytes;
  topts.stack_buf = opts.stack_buf;
  topts.priority = opts.priority;
  topts.name = opts.name;
  if (!thread_.Start(&WorkQueue::WorkerEntry, this, topts)) {
    running_.store(false, std::memory_order_release);
    return false;
  }
  return true;
}

void WorkQueue::Stop() noexcept {
  {
    pal::LockGuard<pal::Mutex> lk(mu_);
    stop_requested_.store(true, std::memory_order_release);
    cv_.NotifyAll();
  }
  if (thread_.joinable()) {
    thread_.Join();
  }
  running_.store(false, std::memory_order_release);
}

bool WorkQueue::ScheduleNow(WorkItem &item) noexcept {
  if (!item.fn_) return false;
  pal::LockGuard<pal::Mutex> lk(mu_);
  WorkQueue *cur = item.queue_.load(std::memory_order_acquire);
  if (cur != nullptr && cur != this) {
    return false;
  }
  if (cur == nullptr) {
    item.queue_.store(this, std::memory_order_release);
  }

  switch (item.state_) {
    case WorkItem::State::kIdle:
      PushReadyLocked(&item);
      cv_.NotifyOne();
      return true;
    case WorkItem::State::kQueued:
      // Coalesce duplicate schedules into a single O(1) run!
      return true;
    case WorkItem::State::kDelayed:
      // Promote pending delayed work to immediate ready execution.
      UnlinkDelayedLocked(&item);
      PushReadyLocked(&item);
      cv_.NotifyOne();
      return true;
    case WorkItem::State::kRunning:
    case WorkItem::State::kRunningDelayed:
      item.state_ = WorkItem::State::kRunningRescheduled;
      return true;
    case WorkItem::State::kRunningRescheduled:
      return true;
  }
  return false;
}

bool WorkQueue::ScheduleDelayed(WorkItem &item, uint64_t delay_ns) noexcept {
  if (delay_ns == 0u) {
    return ScheduleNow(item);
  }
  const uint64_t deadline = AddSaturated(pal::MonotonicTimeNs(), delay_ns);
  return ScheduleAt(item, deadline);
}

bool WorkQueue::ScheduleAt(WorkItem &item, uint64_t deadline_ns) noexcept {
  if (!item.fn_) return false;
  pal::LockGuard<pal::Mutex> lk(mu_);
  WorkQueue *cur = item.queue_.load(std::memory_order_acquire);
  if (cur != nullptr && cur != this) {
    return false;
  }
  if (cur == nullptr) {
    item.queue_.store(this, std::memory_order_release);
  }

  switch (item.state_) {
    case WorkItem::State::kIdle:
      InsertDelayedLocked(&item, deadline_ns);
      if (delayed_head_ == &item) {
        cv_.NotifyOne();
      }
      return true;
    case WorkItem::State::kQueued:
      // Already queued to run immediately — keep immediate run!
      return true;
    case WorkItem::State::kDelayed:
      // Coalesce by keeping the earlier deadline!
      if (deadline_ns < item.deadline_ns_) {
        UnlinkDelayedLocked(&item);
        InsertDelayedLocked(&item, deadline_ns);
        if (delayed_head_ == &item) {
          cv_.NotifyOne();
        }
      }
      return true;
    case WorkItem::State::kRunning:
      item.deadline_ns_ = deadline_ns;
      item.state_ = WorkItem::State::kRunningDelayed;
      return true;
    case WorkItem::State::kRunningDelayed:
      if (deadline_ns < item.deadline_ns_) {
        item.deadline_ns_ = deadline_ns;
      }
      return true;
    case WorkItem::State::kRunningRescheduled:
      return true;
  }
  return false;
}

bool WorkQueue::Cancel(WorkItem &item) noexcept {
  pal::LockGuard<pal::Mutex> lk(mu_);
  if (item.queue_.load(std::memory_order_acquire) != this) return false;
  switch (item.state_) {
    case WorkItem::State::kQueued:
      UnlinkReadyLocked(&item);
      item.state_ = WorkItem::State::kIdle;
      return true;
    case WorkItem::State::kDelayed:
      UnlinkDelayedLocked(&item);
      item.state_ = WorkItem::State::kIdle;
      return true;
    case WorkItem::State::kRunningRescheduled:
    case WorkItem::State::kRunningDelayed:
      item.state_ = WorkItem::State::kRunning;
      return true;
    default:
      return false;
  }
}

void WorkQueue::CancelAndWait(WorkItem &item) noexcept {
  pal::LockGuard<pal::Mutex> lk(mu_);
  if (item.queue_.load(std::memory_order_acquire) != this) return;
  if (item.state_ == WorkItem::State::kQueued) {
    UnlinkReadyLocked(&item);
    item.state_ = WorkItem::State::kIdle;
    return;
  }
  if (item.state_ == WorkItem::State::kDelayed) {
    UnlinkDelayedLocked(&item);
    item.state_ = WorkItem::State::kIdle;
    return;
  }
  if (item.state_ == WorkItem::State::kRunningRescheduled ||
      item.state_ == WorkItem::State::kRunningDelayed) {
    item.state_ = WorkItem::State::kRunning;
  }
  if (item.state_ == WorkItem::State::kRunning) {
    // Avoid self-deadlock if called from within the callback itself.
    if (worker_tid_ == pal::CurrentThreadId()) {
      return;
    }
    done_cv_.Wait(mu_, [&]() noexcept {
      return item.state_ == WorkItem::State::kIdle;
    });
  }
}

bool WorkQueue::RunOnce(int64_t timeout_ns) noexcept {
  const bool infinite = (timeout_ns < 0);
  const uint64_t end_ns =
      infinite ? UINT64_MAX
               : AddSaturated(pal::MonotonicTimeNs(),
                              static_cast<uint64_t>(timeout_ns));

  WorkItem *item = nullptr;
  WorkFn fn = nullptr;
  void *ctx = nullptr;

  {
    pal::LockGuard<pal::Mutex> lk(mu_);
    for (;;) {
      const uint64_t now_ns = pal::MonotonicTimeNs();
      PromoteDueDelayedLocked(now_ns);
      if (ready_head_ != nullptr) {
        item = PopReadyLocked();
        item->state_ = WorkItem::State::kRunning;
        fn = item->fn_;
        ctx = item->ctx_;
        worker_tid_ = pal::CurrentThreadId();
        break;
      }
      if (stop_requested_.load(std::memory_order_acquire)) {
        return false;
      }
      if (timeout_ns == 0) {
        return false;
      }

      uint64_t wait_until = end_ns;
      if (delayed_head_ != nullptr && delayed_head_->deadline_ns_ < wait_until) {
        wait_until = delayed_head_->deadline_ns_;
      }

      if (wait_until == UINT64_MAX) {
        cv_.Wait(mu_);
      } else {
        if (now_ns >= wait_until) {
          if (!infinite && now_ns >= end_ns && delayed_head_ == nullptr) {
            return false;
          }
          if (!infinite && now_ns >= end_ns &&
              (delayed_head_ == nullptr || delayed_head_->deadline_ns_ > now_ns)) {
            return false;
          }
          continue;
        }
        (void)cv_.WaitUntilNs(mu_, wait_until);
        if (!infinite && pal::MonotonicTimeNs() >= end_ns &&
            ready_head_ == nullptr &&
            (delayed_head_ == nullptr ||
             delayed_head_->deadline_ns_ > pal::MonotonicTimeNs())) {
          return false;
        }
      }
    }
  }

  // Execute outside mutex so publishers/ISRs can schedule concurrently!
  if (fn) {
    fn(ctx);
  }
  executed_count_.fetch_add(1u, std::memory_order_relaxed);

  {
    pal::LockGuard<pal::Mutex> lk(mu_);
    worker_tid_ = 0u;
    if (item->state_ == WorkItem::State::kRunningRescheduled) {
      PushReadyLocked(item);
      cv_.NotifyOne();
    } else if (item->state_ == WorkItem::State::kRunningDelayed) {
      const uint64_t dl = item->deadline_ns_;
      InsertDelayedLocked(item, dl);
      if (delayed_head_ == item) {
        cv_.NotifyOne();
      }
    } else {
      item->state_ = WorkItem::State::kIdle;
    }
    done_cv_.NotifyAll();
  }
  return true;
}

void WorkQueue::WorkerLoop() noexcept {
  while (!stop_requested_.load(std::memory_order_acquire)) {
    (void)RunOnce(-1);
  }
  // Drain any items already queued before stop? No — stop promptly cleanly.
  running_.store(false, std::memory_order_release);
}

}  // namespace wq
}  // namespace umx
