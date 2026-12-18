#include "device_master.h"

#include <pthread.h>

#include <atomic>
#include <new>
#include <type_traits>

#include "base/allocator.h"
#include "base/mutex.h"
#include "device_node.h"

static_assert(sizeof(std::atomic<void *>) == sizeof(void *),
              "std::atomic<void*> must match void* size for C/C++ ABI compatibility");
static_assert(alignof(std::atomic<void *>) == alignof(void *),
              "std::atomic<void*> must match void* alignment for C/C++ ABI compatibility");
static_assert(sizeof(uorb::DeviceMaster) == sizeof(void *),
              "DeviceMaster should contain only node_list_ (lock is pthread_once-initialized)");

namespace {

pthread_once_t g_master_lock_once = PTHREAD_ONCE_INIT;
pthread_mutex_t g_master_lock;

void InitMasterLock() {
  uorb::base::InitMutexPI(&g_master_lock);
}

class MasterLockGuard {
 public:
  MasterLockGuard() {
    (void)pthread_once(&g_master_lock_once, InitMasterLock);
    pthread_mutex_lock(&g_master_lock);
  }
  ~MasterLockGuard() { pthread_mutex_unlock(&g_master_lock); }

  MasterLockGuard(const MasterLockGuard &) = delete;
  MasterLockGuard &operator=(const MasterLockGuard &) = delete;
};

}  // namespace

uorb::DeviceMaster uorb::DeviceMaster::instance_;

orb_err uorb::DeviceMaster::CreateAdvertiser(const orb_metadata &meta, DeviceNode **out) {
  DeviceNode *device_node = nullptr;
  const orb_err err = OpenDeviceNode(meta, &device_node);
  if (err != ORB_OK) {
    return err;
  }
  device_node->add_publisher();
  *out = device_node;
  return ORB_OK;
}

uorb::DeviceNode *uorb::DeviceMaster::GetDeviceNode(const orb_metadata &meta) const {
  if (!meta.o_node) {
    return nullptr;
  }
  return static_cast<DeviceNode *>(meta.o_node->load(std::memory_order_acquire));
}

bool uorb::DeviceMaster::TopicExists(const orb_metadata &meta) const {
  auto *device_node = GetDeviceNode(meta);
  return device_node && device_node->publisher_count() > 0;
}

bool uorb::DeviceMaster::GetTopicStatus(const orb_metadata &meta, orb_status *status) const {
  auto *device_node = GetDeviceNode(meta);
  if (!device_node) {
    return false;
  }

  if (status) {
    device_node->FillStatus(status);
  }

  return true;
}

size_t uorb::DeviceMaster::ForEachTopic(orb_topic_visitor_fn visitor, void *ctx) const {
  if (!visitor) {
    return 0;
  }

  // Snapshot the head of node_list_ under g_master_lock. Because DeviceNodes are persistent
  // and only ever prepended via push_front(), existing nodes' `next` pointers are
  // immutable once linked — so we can safely walk outside the lock with zero allocations
  // and zero risk of deadlocking if the visitor calls back into uORB APIs.
  intrusive_list::forward_list<DeviceNode, &DeviceNode::device_list_node_>::Iterator it(nullptr);
  {
    MasterLockGuard lg;
    it = node_list_.begin();
  }

  size_t visited = 0;
  const auto end = node_list_.end();
  for (; it != end; ++it) {
    const DeviceNode &node = *it;
    orb_status status{};
    node.FillStatus(&status);
    ++visited;
    if (!visitor(&node.meta(), &status, ctx)) {
      break;
    }
  }
  return visited;
}

uorb::DeviceNode *uorb::DeviceMaster::CreateNodeLocked(const orb_metadata &meta) {
  static_assert(std::is_trivially_destructible<decltype(node_list_)>::value,
                "DeviceMaster::node_list_ must be trivially destructible");
  const size_t total_bytes = DeviceNode::AllocationSize(meta);
  if (total_bytes == 0u) {
    return nullptr;
  }
  void *raw = base::Allocator::Alloc(total_bytes);
  if (!raw) {
    return nullptr;
  }
  auto *node = new (raw) DeviceNode(meta);
  node_list_.push_front(*node);
  meta.o_node->store(node, std::memory_order_release);
  return node;
}

orb_err uorb::DeviceMaster::OpenDeviceNode(const orb_metadata &meta, DeviceNode **out) {
  if (!meta.o_node) {
    return ORB_ERR_INVALID;
  }

  // Lock-free O(1) fast path: DeviceNodes are persistent once created.
  auto *device_node = static_cast<DeviceNode *>(meta.o_node->load(std::memory_order_acquire));
  if (device_node) {
    *out = device_node;
    return ORB_OK;
  }

  MasterLockGuard lg;

  device_node = static_cast<DeviceNode *>(meta.o_node->load(std::memory_order_relaxed));
  if (device_node) {
    *out = device_node;
    return ORB_OK;
  }

  device_node = CreateNodeLocked(meta);
  if (!device_node) {
    return ORB_ERR_NO_MEM;
  }

  *out = device_node;
  return ORB_OK;
}
