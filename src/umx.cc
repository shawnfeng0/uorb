/**
 * @file umx.cpp
 * A lightweight object broker.
 */

#include <umx/umx.h>

#include <new>

#include "base/allocator.h"
#include "device_master.h"
#include "device_node.h"

namespace umx {
namespace base {
std::atomic<umx_alloc_fn> Allocator::alloc_fn_{nullptr};
std::atomic<umx_free_fn> Allocator::free_fn_{nullptr};
}  // namespace base
}  // namespace umx

using namespace umx;

// ReceiverLocal: internal struct representing a UMX subscription.
// Inherits umx::ev::EventSource directly so any subscriber handle can be added
// to a umx_ev loop via umx_sub_event_source() with zero extra allocation
// and zero synchronous user-callback hooks.
struct ReceiverLocal final : public umx::ev::EventSource {
  DeviceNode &dev;
  unsigned last_generation;
  std::atomic<uint64_t> dropped_count{0};
  detail::WaiterEntry waiter_entry;
  std::atomic<bool> waiter_registered{false};

  explicit ReceiverLocal(DeviceNode &device_node)
      : dev(device_node),
        last_generation(device_node.initial_generation()),
        waiter_entry{this, {}} {
    device_node.add_subscriber();
  }

  ~ReceiverLocal() override {
    if (waiter_registered.exchange(false, std::memory_order_acq_rel)) {
      dev.UnregisterWaiter(&waiter_entry);
    }
    dev.remove_subscriber();
  }

  bool is_owned_by_umx_ev() const override { return false; }

  bool is_ready() const override { return updates_available() > 0; }

  umx_ev_err SetWakeup(umx::ev::EventPoll *poll) override {
    const umx_ev_err err = EventSource::SetWakeup(poll);
    if (err != UMX_EV_OK) {
      return err;
    }
    if (!waiter_registered.exchange(true, std::memory_order_acq_rel)) {
      if (!dev.RegisterWaiter(&waiter_entry)) {
        waiter_registered.store(false, std::memory_order_release);
        ClearWakeup();
        return UMX_EV_ERR_INVALID;
      }
    }
    return UMX_EV_OK;
  }

  void OnRemoved() override {
    if (waiter_registered.exchange(false, std::memory_order_acq_rel)) {
      dev.UnregisterWaiter(&waiter_entry);
    }
  }

  bool Copy(void *buffer) {
    uint64_t dropped = 0;
    const bool ok = dev.Copy(buffer, &last_generation, &dropped);
    if (dropped > 0) {
      dropped_count.fetch_add(dropped, std::memory_order_relaxed);
    }
    return ok;
  }
  unsigned updates_available() const { return dev.updates_available(last_generation); }
};

#ifndef UMX_GIT_TAG
#define UMX_GIT_TAG "v0.0.0-0-unknown"
#endif

umx_err umx_pub_create(umx_pub_t *pub, const struct umx_metadata *meta) {
  static_assert(sizeof(umx_pub_t) == sizeof(void *),
                "umx_pub_t must have same layout as void*");
  static_assert(sizeof(umx_sub_t) == sizeof(void *),
                "umx_sub_t must have same layout as void*");
  return umx_pub_create_multi(pub, meta, nullptr);
}

umx_err umx_pub_create_multi(umx_pub_t *pub, const struct umx_metadata *meta, unsigned int *instance) {
  if (!pub || !meta) {
    return UMX_ERR_INVALID;
  }
  auto &meta_ = *meta;
  auto &device_master = DeviceMaster::get_instance();
  DeviceNode *dev_ = nullptr;
  umx_err err = device_master.CreateAdvertiser(meta_, instance, &dev_);
  if (err != UMX_OK) {
    return err;
  }

  pub->_handle = reinterpret_cast<void *>(dev_);
  return UMX_OK;
}

void umx_pub_destroy(umx_pub_t *pub) {
  if (!pub || !pub->_handle) {
    return;
  }

  auto *dev = reinterpret_cast<umx::DeviceNode *>(pub->_handle);
  dev->remove_publisher();

  pub->_handle = nullptr;
}

umx_err umx_pub_publish(umx_pub_t pub, const void *data) {
  if (!pub._handle || !data) {
    return UMX_ERR_INVALID;
  }

  auto &dev = *reinterpret_cast<umx::DeviceNode *>(pub._handle);
  return dev.Publish(data) ? UMX_OK : UMX_ERR_NO_MEM;
}

umx_err umx_pub_loan(umx_pub_t pub, void **out_msg) {
  if (!pub._handle || !out_msg) {
    return UMX_ERR_INVALID;
  }

  auto &dev = *reinterpret_cast<umx::DeviceNode *>(pub._handle);
  return dev.Loan(out_msg);
}

umx_err umx_pub_publish_loaned(umx_pub_t pub, void *loaned_msg) {
  if (!pub._handle || !loaned_msg) {
    return UMX_ERR_INVALID;
  }

  auto &dev = *reinterpret_cast<umx::DeviceNode *>(pub._handle);
  return dev.PublishLoaned(loaned_msg);
}

void umx_pub_discard_loan(umx_pub_t pub, void *loaned_msg) {
  if (!pub._handle || !loaned_msg) {
    return;
  }

  auto &dev = *reinterpret_cast<umx::DeviceNode *>(pub._handle);
  dev.DiscardLoan(loaned_msg);
}

umx_err umx_pub_publish_once(const struct umx_metadata *meta, const void *data) {
  if (!meta || !data) {
    return UMX_ERR_INVALID;
  }

  auto &device_master = DeviceMaster::get_instance();
  DeviceNode *dev = nullptr;
  umx_err err = device_master.OpenDeviceNode(*meta, 0, &dev);
  if (err != UMX_OK) {
    return err;
  }

  dev->mark_untracked_publisher();
  return dev->Publish(data) ? UMX_OK : UMX_ERR_NO_MEM;
}

umx_err umx_sub_create(umx_sub_t *sub, const struct umx_metadata *meta) {
  return umx_sub_create_multi(sub, meta, 0);
}

umx_err umx_sub_create_multi(umx_sub_t *sub, const struct umx_metadata *meta, unsigned int instance) {
  if (!sub || !meta) {
    return UMX_ERR_INVALID;
  }

  DeviceMaster &device_master = umx::DeviceMaster::get_instance();

  DeviceNode *dev = nullptr;
  umx_err err = device_master.OpenDeviceNode(*meta, instance, &dev);
  if (err != UMX_OK) {
    return err;
  }

  auto *subscriber = base::Allocator::New<ReceiverLocal>(*dev);
  if (!subscriber) {
    return UMX_ERR_NO_MEM;
  }

  sub->_handle = reinterpret_cast<void *>(subscriber);
  return UMX_OK;
}

void umx_sub_destroy(umx_sub_t *sub) {
  if (!sub || !sub->_handle) {
    return;
  }

  auto *r = reinterpret_cast<ReceiverLocal *>(sub->_handle);
  base::Allocator::Delete(r);
  sub->_handle = nullptr;
}

umx_err umx_sub_copy(umx_sub_t sub, void *buffer) {
  if (!sub._handle || !buffer) {
    return UMX_ERR_INVALID;
  }

  auto &r = *reinterpret_cast<ReceiverLocal *>(sub._handle);

  return r.Copy(buffer) ? UMX_OK : UMX_ERR_NO_ENTRY;
}

umx_err umx_sub_copy_once(const struct umx_metadata *meta, void *buffer) {
  if (!meta || !buffer) {
    return UMX_ERR_INVALID;
  }

  if (meta->durability == UMX_DURABILITY_VOLATILE) {
    return UMX_ERR_NO_ENTRY;
  }

  auto &device_master = DeviceMaster::get_instance();
  DeviceNode *dev = nullptr;
  umx_err err = device_master.OpenDeviceNode(*meta, 0, &dev);
  if (err != UMX_OK) {
    return err;
  }

  dev->mark_untracked_subscriber();
  unsigned last_generation_ = dev->initial_generation();
  return dev->Copy(buffer, &last_generation_) ? UMX_OK : UMX_ERR_NO_ENTRY;
}

bool umx_sub_check_update(umx_sub_t sub) {
  if (!sub._handle) {
    return false;
  }

  auto &r = *reinterpret_cast<ReceiverLocal *>(sub._handle);

  return r.updates_available() > 0;
}

uint64_t umx_sub_dropped_count(umx_sub_t sub) {
  if (!sub._handle) {
    return 0;
  }

  auto &r = *reinterpret_cast<ReceiverLocal *>(sub._handle);
  return r.dropped_count.load(std::memory_order_relaxed);
}

umx_ev_source_t umx_sub_event_source(umx_sub_t sub) {
  umx_ev_source_t src = UMX_EV_SOURCE_INITIALIZER;
  if (!sub._handle) {
    return src;
  }
  auto *r = reinterpret_cast<ReceiverLocal *>(sub._handle);
  src._handle = static_cast<umx::ev::EventSource *>(r);
  return src;
}

bool umx_exists(const struct umx_metadata *meta, unsigned int instance) {
  if (!meta || instance >= UMX_MULTI_MAX_INSTANCES) {
    return false;
  }

  auto &master = DeviceMaster::get_instance();
  return master.TopicExists(*meta, instance);
}

unsigned int umx_group_count(const struct umx_metadata *meta) {
  if (!meta) {
    return 0;
  }

  unsigned int instance = 0;

  for (unsigned int i = 0; i < UMX_MULTI_MAX_INSTANCES; ++i) {
    if (umx_exists(meta, i)) {
      ++instance;
    }
  }
  return instance;
}

umx_err umx_get_topic_status(const struct umx_metadata *meta, unsigned int instance, struct umx_status *status) {
  if (!meta || !status || instance >= UMX_MULTI_MAX_INSTANCES) {
    return UMX_ERR_INVALID;
  }

  auto &master = DeviceMaster::get_instance();
  return master.GetTopicStatus(*meta, instance, status) ? UMX_OK : UMX_ERR_NO_ENTRY;
}

size_t umx_for_each_topic(umx_topic_visitor_fn visitor, void *ctx) {
  auto &master = DeviceMaster::get_instance();
  return master.ForEachTopic(visitor, ctx);
}

umx_err umx_set_allocator(umx_alloc_fn alloc_fn, umx_free_fn free_fn) {
  return base::Allocator::Set(alloc_fn, free_fn);
}

umx_err umx_topic_preallocate(const struct umx_metadata *meta, unsigned int instance) {
  if (!meta || instance >= UMX_MULTI_MAX_INSTANCES) {
    return UMX_ERR_INVALID;
  }
  auto &master = DeviceMaster::get_instance();
  DeviceNode *dev = nullptr;
  const umx_err err = master.OpenDeviceNode(*meta, instance, &dev);
  if (err != UMX_OK) {
    return err;
  }
  return dev->EnsureBuffer() ? UMX_OK : UMX_ERR_NO_MEM;
}

const char *umx_version(void) { return UMX_GIT_TAG; }

const char *umx_strerror(umx_err err) {
  switch (err) {
    case UMX_OK:
      return "OK";
    case UMX_ERR_INVALID:
      return "Invalid argument";
    case UMX_ERR_NO_MEM:
      return "Out of memory";
    case UMX_ERR_BUSY:
      return "Resource busy";
    case UMX_ERR_EXIST:
      return "Already exists";
    case UMX_ERR_NO_ENTRY:
      return "Not found / no data";
    default:
      return "Unknown error";
  }
}
