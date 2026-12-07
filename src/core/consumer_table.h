/**
 * @file consumer_table.h
 * Internal shared lock-free ConsumerTable primitives for UMX channels
 * (InlineRing & ZeroCopyRing):
 *   - Same-topic mixed kStrict / kBestEffort subscribers
 *   - RetentionPolicy::kAtLeastOneConsumed
 *   - Kafka-style competing ConsumerGroup (group_id != 0) with provably
 *     race-free in-flight protection (32-bit atomics only, Cortex-M3 safe)
 *   - Deterministic SIGKILL (ESRCH PID) crash reclamation on POSIX SHM
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <atomic>
#include <new>

#include <umx/channel_header.h>
#include <umx_pal/pal.h>

#if UMX_ENABLE_SHM
#include <errno.h>
#include <signal.h>
#include <unistd.h>
#endif

namespace umx {
namespace detail {

constexpr uint32_t kConsumerFree = 0u;
constexpr uint32_t kConsumerActive = 1u;
constexpr uint32_t kConsumerStateMask = 0x3u;
constexpr uint32_t kConsumerStrictBit = 1u << 2u;
constexpr uint32_t kConsumerMemberShift = 3u;
constexpr uint32_t kConsumerMemberMask = 0x1FFFu;
constexpr uint32_t kConsumerMemberInc = 1u << 3u;
constexpr uint32_t kConsumerInflightShift = 16u;
constexpr uint32_t kConsumerInflightMask = 0xFFFFu;
constexpr uint32_t kConsumerInflightInc = 1u << 16u;

inline uint32_t ConsumerState(uint32_t sf) noexcept {
  return sf & kConsumerStateMask;
}

inline bool ConsumerIsStrict(uint32_t sf) noexcept {
  return (sf & kConsumerStrictBit) != 0u;
}

inline uint32_t ConsumerMembers(uint32_t sf) noexcept {
  return (sf >> kConsumerMemberShift) & kConsumerMemberMask;
}

inline uint32_t ConsumerInflight(uint32_t sf) noexcept {
  return (sf >> kConsumerInflightShift) & kConsumerInflightMask;
}

inline uint32_t MakeConsumerStateFlags(bool is_strict, uint32_t members) noexcept {
  return kConsumerActive | (is_strict ? kConsumerStrictBit : 0u) |
         ((members & kConsumerMemberMask) << kConsumerMemberShift);
}

inline uint32_t CurrentOsPid() noexcept {
#if UMX_ENABLE_SHM
  return static_cast<uint32_t>(::getpid());
#else
  return 0u;
#endif
}

inline bool IsOsProcessDead(uint32_t pid_u32) noexcept {
#if UMX_ENABLE_SHM
  if (pid_u32 == 0u) {
    return false;
  }
  const pid_t pid = static_cast<pid_t>(pid_u32);
  if (pid <= 0) {
    return false;
  }
  return ::kill(pid, 0) == -1 && errno == ESRCH;
#else
  (void)pid_u32;
  return false;
#endif
}

inline void AdvanceSeqMonotonicAtomic(std::atomic<uint32_t> *target,
                                      uint32_t desired_seq) noexcept {
  desired_seq &= kSeqMask;
  uint32_t cur = target->load(std::memory_order_relaxed);
  while (SeqAfter(desired_seq, cur & kSeqMask)) {
    if (target->compare_exchange_weak(cur, desired_seq,
                                      std::memory_order_seq_cst,
                                      std::memory_order_relaxed)) {
      break;
    }
  }
}

inline void SubClampedAtomic(std::atomic<uint32_t> *target,
                             uint32_t delta) noexcept {
  uint32_t cur = target->load(std::memory_order_acquire);
  while (cur > 0u) {
    const uint32_t next = (cur > delta) ? (cur - delta) : 0u;
    if (target->compare_exchange_weak(cur, next, std::memory_order_acq_rel,
                                      std::memory_order_acquire)) {
      break;
    }
  }
}

inline bool ResolveEffectiveStrict(const ChannelContractHeader *contract,
                                   DeliveryMode delivery) noexcept {
  if (delivery == DeliveryMode::kStrict) return true;
  if (delivery == DeliveryMode::kBestEffort) return false;
  return contract->overflow_policy ==
         static_cast<uint8_t>(OverflowPolicy::kRejectNew);
}

inline void ConsumerTableInit(ConsumerEntry *table, uint32_t slots) noexcept {
  for (uint32_t i = 0u; i < slots; ++i) {
    auto *e = ::new (table + i) ConsumerEntry{};
    e->state_flags.store(kConsumerFree, std::memory_order_relaxed);
    e->group_id.store(0u, std::memory_order_relaxed);
    e->claim_seq.store(0u, std::memory_order_relaxed);
    e->safe_seq.store(0u, std::memory_order_relaxed);
    e->enter_epoch.store(0u, std::memory_order_relaxed);
    e->owner_pid.store(0u, std::memory_order_relaxed);
    e->epoch.store(0u, std::memory_order_relaxed);
    e->reserved.store(0u, std::memory_order_relaxed);
  }
}

/// Cold-path spinlock guard (used ONLY by Bind/Close/Reclaim/EpochResync —
/// NEVER on Publish/TryTake/HasData hot paths). Recovers automatically if a
/// peer process was SIGKILLed while holding the lock.
class ConsumerTableLockGuard {
 public:
  ConsumerTableLockGuard(ChannelHotHeader *hot, uint32_t my_pid) noexcept
      : hot_(hot) {
    const uint32_t lock_val = 0x80000000u | (my_pid & 0x7FFFFFFFu);
    uint32_t iter = 0u;
    for (;;) {
      uint32_t expected = 0u;
      if (hot_->consumer_table_lock.compare_exchange_weak(
              expected, lock_val, std::memory_order_acq_rel,
              std::memory_order_acquire)) {
        return;
      }
      if (iter >= 64u) {
        const uint32_t holder_pid = expected & 0x7FFFFFFFu;
        if (holder_pid != 0u && IsOsProcessDead(holder_pid)) {
          if (hot_->consumer_table_lock.compare_exchange_strong(
                  expected, lock_val, std::memory_order_acq_rel,
                  std::memory_order_acquire)) {
            return;
          }
        }
      }
      pal::SpinBackoffStep(iter);
      ++iter;
    }
  }

  ~ConsumerTableLockGuard() noexcept {
    hot_->consumer_table_lock.store(0u, std::memory_order_release);
  }

  ConsumerTableLockGuard(const ConsumerTableLockGuard &) = delete;
  ConsumerTableLockGuard &operator=(const ConsumerTableLockGuard &) = delete;

 private:
  ChannelHotHeader *hot_;
};

/// Reclaim all ConsumerEntry slots owned by `dead_owner_id` (caller holds lock).
inline uint32_t ConsumerTableReclaimOwnerLocked(ChannelHotHeader *hot,
                                                ConsumerEntry *table,
                                                uint32_t slots,
                                                uint32_t dead_owner_id,
                                                bool dec_active_subs) noexcept {
  if (dead_owner_id == 0u) return 0u;
  uint32_t reclaimed = 0u;
  for (uint32_t i = 0u; i < slots; ++i) {
    ConsumerEntry *e = table + i;
    const uint32_t sf = e->state_flags.load(std::memory_order_acquire);
    if (ConsumerState(sf) != kConsumerActive) continue;
    if (e->owner_pid.load(std::memory_order_acquire) != dead_owner_id) continue;

    if (ConsumerIsStrict(sf)) {
      hot->strict_mask.fetch_and(~(1u << i), std::memory_order_acq_rel);
    }
    if (dec_active_subs) {
      const uint32_t members = ConsumerMembers(sf);
      SubClampedAtomic(&hot->active_subs, members > 0u ? members : 1u);
    }
    e->group_id.store(0u, std::memory_order_relaxed);
    e->owner_pid.store(0u, std::memory_order_relaxed);
    e->state_flags.store(kConsumerFree, std::memory_order_release);
    ++reclaimed;
  }
  return reclaimed;
}

inline uint32_t ConsumerTableReclaimStaleLocked(ChannelHotHeader *hot,
                                                ConsumerEntry *table,
                                                uint32_t slots,
                                                bool dec_active_subs) noexcept {
  uint32_t total = 0u;
  for (uint32_t i = 0u; i < slots; ++i) {
    ConsumerEntry *e = table + i;
    const uint32_t sf = e->state_flags.load(std::memory_order_acquire);
    if (ConsumerState(sf) != kConsumerActive) continue;
    const uint32_t pid = e->owner_pid.load(std::memory_order_acquire);
    if (IsOsProcessDead(pid)) {
      total += ConsumerTableReclaimOwnerLocked(hot, table, slots, pid,
                                               dec_active_subs);
    }
  }
  return total;
}

inline uint32_t ConsumerTableReclaimOwner(ChannelHotHeader *hot,
                                          ConsumerEntry *table, uint32_t slots,
                                          uint32_t dead_owner_id,
                                          bool dec_active_subs) noexcept {
  if (!hot || !table || slots == 0u || dead_owner_id == 0u) return 0u;
  ConsumerTableLockGuard lk(hot, CurrentOsPid());
  return ConsumerTableReclaimOwnerLocked(hot, table, slots, dead_owner_id,
                                         dec_active_subs);
}

inline uint32_t ConsumerTableReclaimStale(ChannelHotHeader *hot,
                                          ConsumerEntry *table, uint32_t slots,
                                          bool dec_active_subs) noexcept {
  if (!hot || !table || slots == 0u) return 0u;
  // Quick lock-free check first: avoid touching consumer_table_lock if nothing active.
  bool any_active = false;
  for (uint32_t i = 0u; i < slots; ++i) {
    const uint32_t sf = table[i].state_flags.load(std::memory_order_acquire);
    if (ConsumerState(sf) == kConsumerActive &&
        IsOsProcessDead(table[i].owner_pid.load(std::memory_order_acquire))) {
      any_active = true;
      break;
    }
  }
  if (!any_active) return 0u;
  ConsumerTableLockGuard lk(hot, CurrentOsPid());
  return ConsumerTableReclaimStaleLocked(hot, table, slots, dec_active_subs);
}

/// Bind a strict standalone subscriber (`group_id == 0`) or a competing
/// consumer group member (`group_id != 0`) into the shared ConsumerTable.
inline umx_err ConsumerTableBind(ChannelHotHeader *hot, ConsumerEntry *table,
                                 uint32_t slots, uint32_t group_id,
                                 bool is_strict, uint32_t initial_seq,
                                 bool anchor_from_current, uint32_t cur_epoch,
                                 uint32_t owner_pid, bool dec_stale_active_subs,
                                 int8_t *out_slot,
                                 bool *out_created_new) noexcept {
  if (!hot || !table || slots == 0u || slots > kMaxTrackedConsumers ||
      !out_slot) {
    return UMX_ERR_INVALID;
  }
  ConsumerTableLockGuard lk(hot, owner_pid != 0u ? owner_pid : CurrentOsPid());

  // 1. If joining an existing consumer group, attach as an additional member.
  if (group_id != 0u) {
    for (uint32_t i = 0u; i < slots; ++i) {
      ConsumerEntry *e = table + i;
      uint32_t sf = e->state_flags.load(std::memory_order_acquire);
      if (ConsumerState(sf) != kConsumerActive) continue;
      if (e->group_id.load(std::memory_order_acquire) != group_id) continue;

      if (ConsumerIsStrict(sf) != is_strict) {
        return UMX_ERR_QOS_MISMATCH;
      }
      for (;;) {
        if (ConsumerMembers(sf) >= kConsumerMemberMask) {
          return UMX_ERR_BUSY;
        }
        if (e->state_flags.compare_exchange_weak(
                sf, sf + kConsumerMemberInc, std::memory_order_acq_rel,
                std::memory_order_acquire)) {
          break;
        }
      }
      const uint32_t prev_pid = e->owner_pid.load(std::memory_order_relaxed);
      if (owner_pid != 0u && (prev_pid == 0u || IsOsProcessDead(prev_pid))) {
        e->owner_pid.store(owner_pid, std::memory_order_release);
      }
      *out_slot = static_cast<int8_t>(i);
      if (out_created_new) *out_created_new = false;
      return UMX_OK;
    }
  }

  // 2. Allocate a new ConsumerEntry slot (reclaiming dead PIDs if full).
  int free_idx = -1;
  for (int attempt = 0; attempt < 2; ++attempt) {
    for (uint32_t i = 0u; i < slots; ++i) {
      if (ConsumerState(table[i].state_flags.load(std::memory_order_acquire)) ==
          kConsumerFree) {
        free_idx = static_cast<int>(i);
        break;
      }
    }
    if (free_idx >= 0) break;
    if (attempt == 0 &&
        ConsumerTableReclaimStaleLocked(hot, table, slots,
                                        dec_stale_active_subs) > 0u) {
      continue;
    }
    break;
  }
  if (free_idx < 0) {
    return UMX_ERR_BUSY;
  }

  ConsumerEntry *e = table + free_idx;
  const uint32_t seq0 = initial_seq & kSeqMask;
  e->group_id.store(group_id, std::memory_order_relaxed);
  e->claim_seq.store(seq0, std::memory_order_relaxed);
  e->safe_seq.store(seq0, std::memory_order_relaxed);
  e->enter_epoch.store(0u, std::memory_order_relaxed);
  e->owner_pid.store(owner_pid, std::memory_order_relaxed);
  e->epoch.store(cur_epoch, std::memory_order_relaxed);
  e->reserved.store(0u, std::memory_order_relaxed);
  e->state_flags.store(MakeConsumerStateFlags(is_strict, 1u),
                       std::memory_order_release);

  if (is_strict) {
    hot->strict_mask.fetch_or(1u << static_cast<uint32_t>(free_idx),
                              std::memory_order_acq_rel);
    if (anchor_from_current) {
      // Linearize "from current" after strict_mask is visible to publishers so
      // no concurrent publish immediately prior to mask visibility can overrun.
      const uint32_t fresh_write =
          hot->write_seq.load(std::memory_order_acquire) & kSeqMask;
      e->claim_seq.store(fresh_write, std::memory_order_release);
      e->safe_seq.store(fresh_write, std::memory_order_release);
    }
  }

  *out_slot = static_cast<int8_t>(free_idx);
  if (out_created_new) *out_created_new = true;
  return UMX_OK;
}

/// Unbind one member from ConsumerEntry `slot_idx`. Frees the slot & clears
/// `strict_mask` when the last member disconnects.
inline void ConsumerTableUnbind(ChannelHotHeader *hot, ConsumerEntry *table,
                                uint32_t slots, int8_t slot_idx,
                                uint32_t my_pid) noexcept {
  if (!hot || !table || slot_idx < 0 ||
      static_cast<uint32_t>(slot_idx) >= slots) {
    return;
  }
  ConsumerTableLockGuard lk(hot, my_pid != 0u ? my_pid : CurrentOsPid());
  ConsumerEntry *e = table + slot_idx;
  uint32_t sf = e->state_flags.load(std::memory_order_acquire);
  if (ConsumerState(sf) != kConsumerActive) {
    return;
  }

  uint32_t new_members = 0u;
  for (;;) {
    const uint32_t cur_m = ConsumerMembers(sf);
    if (cur_m <= 1u) {
      new_members = 0u;
      break;
    }
    const uint32_t next_sf = sf - kConsumerMemberInc;
    if (e->state_flags.compare_exchange_weak(sf, next_sf,
                                             std::memory_order_acq_rel,
                                             std::memory_order_acquire)) {
      new_members = cur_m - 1u;
      break;
    }
  }

  if (new_members == 0u) {
    if (ConsumerIsStrict(sf)) {
      hot->strict_mask.fetch_and(~(1u << static_cast<uint32_t>(slot_idx)),
                                 std::memory_order_acq_rel);
    }
    e->group_id.store(0u, std::memory_order_relaxed);
    e->owner_pid.store(0u, std::memory_order_relaxed);
    e->state_flags.store(kConsumerFree, std::memory_order_release);
  }
}

/// Synchronize a group entry's cursors once after a channel epoch change.
inline void ConsumerSyncGroupEpoch(ChannelHotHeader *hot, ConsumerEntry *e,
                                   uint32_t new_epoch, uint32_t reset_seq,
                                   uint32_t my_pid) noexcept {
  ConsumerTableLockGuard lk(hot, my_pid != 0u ? my_pid : CurrentOsPid());
  if (e->epoch.load(std::memory_order_acquire) != new_epoch) {
    const uint32_t s = reset_seq & kSeqMask;
    e->claim_seq.store(s, std::memory_order_release);
    e->safe_seq.store(s, std::memory_order_release);
    e->epoch.store(new_epoch, std::memory_order_release);
  }
}

/// Lock-free Dekker-epoch in-flight guard for competing group workers.
/// Guarantees `entry->safe_seq` NEVER overtakes any in-flight worker's read
/// while reaching `entry->claim_seq` with zero permanent lag once idle.
class ConsumerInflightGuard {
 public:
  explicit ConsumerInflightGuard(ConsumerEntry *e) noexcept : e_(e) {
    if (e_) {
      e_->enter_epoch.fetch_add(1u, std::memory_order_acq_rel);
      e_->state_flags.fetch_add(kConsumerInflightInc,
                                std::memory_order_seq_cst);
    }
  }

  ~ConsumerInflightGuard() noexcept { Leave(); }

  void Leave() noexcept {
    if (!e_) return;
    ConsumerEntry *e = e_;
    e_ = nullptr;
    const uint32_t prev =
        e->state_flags.fetch_sub(kConsumerInflightInc, std::memory_order_seq_cst);
    if (ConsumerInflight(prev) == 1u) {
      const uint32_t ep1 = e->enter_epoch.load(std::memory_order_acquire);
      const uint32_t s = e->claim_seq.load(std::memory_order_acquire) & kSeqMask;
      const uint32_t st = e->state_flags.load(std::memory_order_acquire);
      const uint32_t ep2 = e->enter_epoch.load(std::memory_order_acquire);
      if (ConsumerInflight(st) == 0u && ep1 == ep2) {
        AdvanceSeqMonotonicAtomic(&e->safe_seq, s);
      }
    }
  }

  ConsumerInflightGuard(const ConsumerInflightGuard &) = delete;
  ConsumerInflightGuard &operator=(const ConsumerInflightGuard &) = delete;

 private:
  ConsumerEntry *e_;
};

/// Compute the unified protection watermark across all active kStrict
/// subscribers/groups, legacy RejectNew 0-subscriber floor_seq, and
/// RetentionPolicy::kAtLeastOneConsumed.
/// Returns true if any protection floor is active (and stores it in *out_min).
inline bool ComputeBackpressureFloor(const ChannelContractHeader *contract,
                                     const ChannelHotHeader *hot,
                                     const ConsumerEntry *table,
                                     uint32_t table_slots, uint32_t cur_write,
                                     uint32_t *out_min,
                                     uint32_t *out_mask = nullptr) noexcept {
  const uint32_t mask = hot->strict_mask.load(std::memory_order_acquire);
  if (out_mask) {
    *out_mask = mask;
  }

  const bool is_reject_new =
      contract->overflow_policy ==
      static_cast<uint8_t>(OverflowPolicy::kRejectNew);
  const bool is_at_least_one =
      contract->retention_policy ==
      static_cast<uint8_t>(RetentionPolicy::kAtLeastOneConsumed);

  if (mask == 0u && !is_reject_new && !is_at_least_one) {
    if (out_min) *out_min = cur_write;
    return false;
  }

  bool have_min = false;
  uint32_t max_lag = 0u;
  uint32_t min_seq = cur_write;

  auto fold = [&](uint32_t raw_c) {
    const uint32_t c = raw_c & kSeqMask;
    const uint32_t lag = SeqDiff(cur_write, c);
    if (lag < kSeqHalf) {
      if (!have_min || lag > max_lag) {
        max_lag = lag;
        min_seq = c;
        have_min = true;
      }
    } else if (!have_min) {
      min_seq = cur_write;
      have_min = true;
    }
  };

  if (mask != 0u) {
    for (uint32_t i = 0u; i < table_slots; ++i) {
      if ((mask & (1u << i)) != 0u) {
        fold(table[i].safe_seq.load(std::memory_order_acquire));
      }
    }
  } else if (is_reject_new) {
    fold(hot->floor_seq.load(std::memory_order_acquire));
  }

  if (is_at_least_one) {
    fold(hot->consumed_seq.load(std::memory_order_acquire));
  }

  if (out_min) {
    *out_min = have_min ? min_seq : cur_write;
  }
  return true;
}

}  // namespace detail
}  // namespace umx
