/**
 * @file uorb.cpp
 * A lightweight object broker.
 */

#include <uorb/uorb.h>

#include <time.h>

#include <new>

#include "base/allocator.h"
#include "device_master.h"
#include "device_node.h"

namespace uorb {
namespace base {
std::atomic<orb_alloc_fn> Allocator::alloc_fn_{nullptr};
std::atomic<orb_free_fn> Allocator::free_fn_{nullptr};
}  // namespace base
}  // namespace uorb

using namespace uorb;

struct ReceiverLocal;

// SubscriberEventSource: lazy uevent::EventSource + WaiterEntry attachment created on
// first orb_sub_event_source() call, freeing polling-only subscribers from EventPoll overhead.
struct SubscriberEventSource final : public detail::WaiterEntry {
  ReceiverLocal &owner;

  explicit SubscriberEventSource(ReceiverLocal &r) : owner(r) {}
  ~SubscriberEventSource() override;

  bool is_owned_by_uevent() const override { return false; }
  bool is_ready() const override;
  void Rearm() override;
  uevent_err SetWakeup(uevent::EventPoll *poll) override;
  void OnRemoved() override;
};

// ReceiverLocal: internal struct representing a uORB subscription.
// Stores only the topic DeviceNode, optional lazy EventSource pointer, and local cursor.
struct ReceiverLocal {
  DeviceNode &dev;
  std::atomic<SubscriberEventSource *> event_source{nullptr};
  unsigned last_generation;

  explicit ReceiverLocal(DeviceNode &device_node)
      : dev(device_node),
        last_generation(device_node.initial_generation()) {
    device_node.add_subscriber();
  }

  ~ReceiverLocal() {
    auto *ev = event_source.exchange(nullptr, std::memory_order_acq_rel);
    if (ev != nullptr) {
      base::Allocator::Delete(ev);
    }
    dev.remove_subscriber();
  }

  uevent::EventSource *GetOrCreateEventSource() {
    auto *ev = event_source.load(std::memory_order_acquire);
    if (ev != nullptr) {
      return ev;
    }
    auto *created = base::Allocator::New<SubscriberEventSource>(*this);
    if (!created) {
      return nullptr;
    }
    SubscriberEventSource *expected = nullptr;
    if (!event_source.compare_exchange_strong(expected, created, std::memory_order_acq_rel,
                                              std::memory_order_acquire)) {
      base::Allocator::Delete(created);
      return expected;
    }
    return created;
  }

  bool Copy(void *buffer) {
    const bool ok = dev.Copy(buffer, &last_generation);
    if (ok) {
      RearmAfterConsume();
    }
    return ok;
  }

  orb_err CopyBytes(void *buffer, size_t buffer_cap, size_t *out_len) {
    const orb_err err = dev.CopyBytes(buffer, buffer_cap, out_len, &last_generation);
    if (err == ORB_OK) {
      RearmAfterConsume();
    }
    return err;
  }

  void RearmAfterConsume() {
    auto *ev = event_source.load(std::memory_order_acquire);
    if (ev != nullptr &&
        ev->waiter_registered.load(std::memory_order_acquire) != 0u &&
        ev->signaled.load(std::memory_order_acquire) != 0u) {
      dev.RearmWaiter(ev);
      if (updates_available() > 0u) {
        ev->notify_waiters();
      }
    }
  }

  unsigned updates_available() const { return dev.updates_available(last_generation); }
};

SubscriberEventSource::~SubscriberEventSource() {
  if (waiter_registered.exchange(0u, std::memory_order_acq_rel) != 0u) {
    owner.dev.UnregisterWaiter(this);
  }
}

bool SubscriberEventSource::is_ready() const { return owner.updates_available() > 0u; }

void SubscriberEventSource::Rearm() {
  if (waiter_registered.load(std::memory_order_acquire) != 0u) {
    owner.dev.RearmWaiter(this);
  }
}

uevent_err SubscriberEventSource::SetWakeup(uevent::EventPoll *poll) {
  const uevent_err err = EventSource::SetWakeup(poll);
  if (err != UEVENT_OK) {
    return err;
  }
  if (waiter_registered.exchange(1u, std::memory_order_acq_rel) == 0u) {
    if (!owner.dev.RegisterWaiter(this)) {
      waiter_registered.store(0u, std::memory_order_release);
      ClearWakeup();
      return UEVENT_ERR_INVALID;
    }
  }
  return UEVENT_OK;
}

void SubscriberEventSource::OnRemoved() {
  if (waiter_registered.exchange(0u, std::memory_order_acq_rel) != 0u) {
    owner.dev.UnregisterWaiter(this);
  }
}

static_assert(sizeof(ReceiverLocal) <= (UINTPTR_MAX > 0xFFFFFFFFu ? 24u : 12u),
              "ReceiverLocal size regression");
static_assert(sizeof(SubscriberEventSource) <= (UINTPTR_MAX > 0xFFFFFFFFu ? 96u : 64u),
              "SubscriberEventSource size regression");

#ifndef UORB_GIT_TAG
#define UORB_GIT_TAG "v0.0.0-0-unknown"
#endif

orb_err orb_pub_create(orb_pub_t *pub, const struct orb_metadata *meta) {
  static_assert(sizeof(orb_pub_t) == sizeof(void *),
                "orb_pub_t must have same layout as void*");
  static_assert(sizeof(orb_sub_t) == sizeof(void *),
                "orb_sub_t must have same layout as void*");
  return orb_pub_create_multi(pub, meta, nullptr);
}

orb_err orb_pub_create_multi(orb_pub_t *pub, const struct orb_metadata *meta, unsigned int *instance) {
  if (!pub || !meta) {
    return ORB_ERR_INVALID;
  }
  auto &meta_ = *meta;
  auto &device_master = DeviceMaster::get_instance();
  DeviceNode *dev_ = nullptr;
  orb_err err = device_master.CreateAdvertiser(meta_, instance, &dev_);
  if (err != ORB_OK) {
    return err;
  }

  pub->_handle = reinterpret_cast<void *>(dev_);
  return ORB_OK;
}

void orb_pub_destroy(orb_pub_t *pub) {
  if (!pub || !pub->_handle) {
    return;
  }

  auto *dev = reinterpret_cast<uorb::DeviceNode *>(pub->_handle);
  dev->remove_publisher();

  pub->_handle = nullptr;
}

orb_err orb_pub_publish(orb_pub_t pub, const void *data) {
  if (!pub._handle || !data) {
    return ORB_ERR_INVALID;
  }

  auto &dev = *reinterpret_cast<uorb::DeviceNode *>(pub._handle);
  return dev.Publish(data);
}

orb_err orb_pub_publish_once(const struct orb_metadata *meta, const void *data) {
  if (!meta || !data || orb_meta_is_bytes(meta)) {
    return ORB_ERR_INVALID;
  }

  auto &device_master = DeviceMaster::get_instance();
  DeviceNode *dev = nullptr;
  orb_err err = device_master.OpenDeviceNode(*meta, 0, &dev);
  if (err != ORB_OK) {
    return err;
  }

  dev->mark_untracked_publisher();
  return dev->Publish(data);
}

orb_err orb_pub_publish_bytes(orb_pub_t pub, const void *data, size_t len) {
  if (!pub._handle || (data == nullptr && len > 0u)) {
    return ORB_ERR_INVALID;
  }

  auto &dev = *reinterpret_cast<uorb::DeviceNode *>(pub._handle);
  return dev.PublishBytes(data, len);
}

orb_err orb_pub_publish_bytes_once(const struct orb_metadata *meta, const void *data, size_t len) {
  if (!meta || !orb_meta_is_bytes(meta) || (data == nullptr && len > 0u)) {
    return ORB_ERR_INVALID;
  }

  auto &device_master = DeviceMaster::get_instance();
  DeviceNode *dev = nullptr;
  orb_err err = device_master.OpenDeviceNode(*meta, 0, &dev);
  if (err != ORB_OK) {
    return err;
  }

  dev->mark_untracked_publisher();
  return dev->PublishBytes(data, len);
}

orb_err orb_pub_loan_bytes(orb_pub_t pub, size_t max_len, orb_bytes_loan_t *loan) {
  if (!pub._handle || !loan) {
    return ORB_ERR_INVALID;
  }
  auto &dev = *reinterpret_cast<uorb::DeviceNode *>(pub._handle);
  return dev.LoanBytes(max_len, loan);
}

orb_err orb_pub_loan_send(orb_bytes_loan_t *loan, size_t actual_len) {
  if (!loan || !loan->_dev) {
    return ORB_ERR_INVALID;
  }
  auto *dev = reinterpret_cast<uorb::DeviceNode *>(loan->_dev);
  return dev->LoanBytesSend(loan, actual_len);
}

void orb_pub_loan_cancel(orb_bytes_loan_t *loan) {
  if (!loan || !loan->_dev) {
    return;
  }
  auto *dev = reinterpret_cast<uorb::DeviceNode *>(loan->_dev);
  dev->LoanBytesCancel(loan);
}

orb_err orb_sub_create(orb_sub_t *sub, const struct orb_metadata *meta) {
  return orb_sub_create_multi(sub, meta, 0);
}

orb_err orb_sub_create_multi(orb_sub_t *sub, const struct orb_metadata *meta, unsigned int instance) {
  if (!sub || !meta) {
    return ORB_ERR_INVALID;
  }

  DeviceMaster &device_master = uorb::DeviceMaster::get_instance();

  DeviceNode *dev = nullptr;
  orb_err err = device_master.OpenDeviceNode(*meta, instance, &dev);
  if (err != ORB_OK) {
    return err;
  }

  auto *subscriber = base::Allocator::New<ReceiverLocal>(*dev);
  if (!subscriber) {
    return ORB_ERR_NO_MEM;
  }

  sub->_handle = reinterpret_cast<void *>(subscriber);
  return ORB_OK;
}

void orb_sub_destroy(orb_sub_t *sub) {
  if (!sub || !sub->_handle) {
    return;
  }

  auto *r = reinterpret_cast<ReceiverLocal *>(sub->_handle);
  base::Allocator::Delete(r);
  sub->_handle = nullptr;
}

orb_err orb_sub_copy(orb_sub_t sub, void *buffer) {
  if (!sub._handle || !buffer) {
    return ORB_ERR_INVALID;
  }

  auto &r = *reinterpret_cast<ReceiverLocal *>(sub._handle);
  if (r.dev.is_bytes()) {
    return ORB_ERR_INVALID;
  }

  return r.Copy(buffer) ? ORB_OK : ORB_ERR_NO_ENTRY;
}

orb_err orb_sub_copy_once(const struct orb_metadata *meta, void *buffer) {
  if (!meta || !buffer || orb_meta_is_bytes(meta)) {
    return ORB_ERR_INVALID;
  }

  if (meta->o_durability == ORB_DURABILITY_VOLATILE) {
    return ORB_ERR_NO_ENTRY;
  }

  auto &device_master = DeviceMaster::get_instance();
  DeviceNode *dev = nullptr;
  orb_err err = device_master.OpenDeviceNode(*meta, 0, &dev);
  if (err != ORB_OK) {
    return err;
  }

  dev->mark_untracked_subscriber();
  unsigned last_generation_ = dev->initial_generation();
  return dev->Copy(buffer, &last_generation_) ? ORB_OK : ORB_ERR_NO_ENTRY;
}

orb_err orb_sub_copy_bytes(orb_sub_t sub, void *buffer, size_t buffer_cap, size_t *out_len) {
  if (!sub._handle || (buffer == nullptr && buffer_cap > 0u)) {
    return ORB_ERR_INVALID;
  }

  auto &r = *reinterpret_cast<ReceiverLocal *>(sub._handle);
  return r.CopyBytes(buffer, buffer_cap, out_len);
}

orb_err orb_sub_copy_bytes_once(const struct orb_metadata *meta, void *buffer,
                                size_t buffer_cap, size_t *out_len) {
  if (!meta || !orb_meta_is_bytes(meta) || (buffer == nullptr && buffer_cap > 0u)) {
    return ORB_ERR_INVALID;
  }

  if (meta->o_durability == ORB_DURABILITY_VOLATILE) {
    return ORB_ERR_NO_ENTRY;
  }

  auto &device_master = DeviceMaster::get_instance();
  DeviceNode *dev = nullptr;
  orb_err err = device_master.OpenDeviceNode(*meta, 0, &dev);
  if (err != ORB_OK) {
    return err;
  }

  dev->mark_untracked_subscriber();
  unsigned pos = dev->initial_generation();
  return dev->CopyBytes(buffer, buffer_cap, out_len, &pos);
}

bool orb_sub_check_update(orb_sub_t sub) {
  if (!sub._handle) {
    return false;
  }

  auto &r = *reinterpret_cast<ReceiverLocal *>(sub._handle);

  return r.updates_available() > 0;
}

uevent_source_t orb_sub_event_source(orb_sub_t sub) {
  uevent_source_t src = UEVENT_SOURCE_INITIALIZER;
  if (!sub._handle) {
    return src;
  }
  auto *r = reinterpret_cast<ReceiverLocal *>(sub._handle);
  src._handle = r->GetOrCreateEventSource();
  return src;
}

bool orb_exists(const struct orb_metadata *meta, unsigned int instance) {
  if (!meta || instance >= ORB_MULTI_MAX_INSTANCES) {
    return false;
  }

  auto &master = DeviceMaster::get_instance();
  return master.TopicExists(*meta, instance);
}

unsigned int orb_group_count(const struct orb_metadata *meta) {
  if (!meta || !meta->o_instances || meta->o_max_instances == 0u) {
    return 0;
  }

  const unsigned int max_instances = (meta->o_max_instances > ORB_MULTI_MAX_INSTANCES)
                                         ? static_cast<unsigned int>(ORB_MULTI_MAX_INSTANCES)
                                         : static_cast<unsigned int>(meta->o_max_instances);
  unsigned int instance = 0;

  for (unsigned int i = 0; i < max_instances; ++i) {
    if (orb_exists(meta, i)) {
      ++instance;
    }
  }
  return instance;
}

orb_err orb_get_topic_status(const struct orb_metadata *meta, unsigned int instance, struct orb_status *status) {
  if (!meta || !status || instance >= ORB_MULTI_MAX_INSTANCES) {
    return ORB_ERR_INVALID;
  }

  auto &master = DeviceMaster::get_instance();
  return master.GetTopicStatus(*meta, instance, status) ? ORB_OK : ORB_ERR_NO_ENTRY;
}

size_t orb_for_each_topic(orb_topic_visitor_fn visitor, void *ctx) {
  auto &master = DeviceMaster::get_instance();
  return master.ForEachTopic(visitor, ctx);
}

orb_err orb_set_allocator(orb_alloc_fn alloc_fn, orb_free_fn free_fn) {
  const orb_err err = base::Allocator::Set(alloc_fn, free_fn);
  if (err == ORB_OK) {
    (void)uevent_set_allocator(alloc_fn, free_fn);
  }
  return err;
}

namespace uorb {
namespace detail {
void *Alloc(size_t size) { return base::Allocator::Alloc(size); }
void Free(void *ptr) { base::Allocator::Free(ptr); }
}  // namespace detail
}  // namespace uorb

orb_err orb_topic_preallocate(const struct orb_metadata *meta, unsigned int instance) {
  if (!meta || instance >= ORB_MULTI_MAX_INSTANCES) {
    return ORB_ERR_INVALID;
  }
  auto &master = DeviceMaster::get_instance();
  DeviceNode *dev = nullptr;
  return master.OpenDeviceNode(*meta, instance, &dev);
}

const char *orb_version(void) { return UORB_GIT_TAG; }

const char *orb_strerror(orb_err err) {
  switch (err) {
    case ORB_OK:
      return "OK";
    case ORB_ERR_INVALID:
      return "Invalid argument";
    case ORB_ERR_NO_MEM:
      return "Out of memory";
    case ORB_ERR_BUSY:
      return "Resource busy";
    case ORB_ERR_EXIST:
      return "Already exists";
    case ORB_ERR_NO_ENTRY:
      return "Not found / no data";
    case ORB_ERR_SIZE:
      return "Message size out of range";
    default:
      return "Unknown error";
  }
}

orb_abstime_us orb_absolute_time_us(void) {
  struct timespec ts = {0, 0};
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<orb_abstime_us>(ts.tv_sec) * 1000000ULL +
         static_cast<orb_abstime_us>(ts.tv_nsec) / 1000ULL;
}
