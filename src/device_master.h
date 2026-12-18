#pragma once

#include "base/intrusive_list/forward_list.h"
#include "device_node.h"
#include "uorb/uorb.h"

namespace uorb {
class DeviceNode;
class DeviceMaster;
}  // namespace uorb

/**
 * Master control device for uorb message device node.
 */
class uorb::DeviceMaster {
 public:
  /**
   * Method to get the singleton instance for the uorb::DeviceMaster.
   * @return DeviceMaster instance reference
   */
  static inline DeviceMaster &get_instance() { return instance_; }

  orb_err CreateAdvertiser(const orb_metadata &meta, DeviceNode **out);

  orb_err OpenDeviceNode(const orb_metadata &meta, DeviceNode **out);
  bool TopicExists(const orb_metadata &meta) const;
  bool GetTopicStatus(const orb_metadata &meta, orb_status *status) const;
  size_t ForEachTopic(orb_topic_visitor_fn visitor, void *ctx) const;

  /**
   * Public interface for GetDeviceNode(). Lock-free acquire read.
   * @return node if exists, nullptr otherwise
   */
  DeviceNode *GetDeviceNode(const orb_metadata &meta) const;

 private:
  DeviceNode *CreateNodeLocked(const orb_metadata &meta);

  constexpr DeviceMaster() noexcept = default;
  ~DeviceMaster() = default;

  static DeviceMaster instance_;

  // Protected by the internal pthread_once-initialized master mutex in device_master.cc
  // (lock-free fast path reads meta.o_node directly). Neither Copy() nor user
  // callbacks acquire the master lock.
  intrusive_list::forward_list<DeviceNode, &DeviceNode::device_list_node_> node_list_;
};
