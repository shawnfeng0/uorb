#include <umx/types.h>

#include <atomic>

namespace {

struct LogState {
  std::atomic<umx_log_fn> fn{nullptr};
  std::atomic<void *> ctx{nullptr};
};

LogState g_log_state;

}  // namespace

extern "C" const char *umx_strerror(umx_err err) {
  switch (err) {
    case UMX_OK:
      return "OK";
    case UMX_ERR_EMPTY:
      return "No sample available";
    case UMX_ERR_FULL:
      return "Channel or buffer pool full";
    case UMX_ERR_TIMEOUT:
      return "Operation timed out";
    case UMX_ERR_BUSY:
      return "Resource busy";
    case UMX_ERR_CANCELED:
      return "Operation canceled";
    case UMX_ERR_INVALID:
      return "Invalid argument";
    case UMX_ERR_NO_MEM:
      return "Out of memory or shared memory space";
    case UMX_ERR_NOT_FOUND:
      return "Resource not found";
    case UMX_ERR_EXIST:
      return "Incompatible resource already exists";
    case UMX_ERR_PERMISSION:
      return "Permission denied";
    case UMX_ERR_TYPE_MISMATCH:
      return "Topic payload type or size mismatch";
    case UMX_ERR_QOS_MISMATCH:
      return "Topic QoS or channel mode mismatch";
    case UMX_ERR_VERSION_MISMATCH:
      return "Incompatible UMX protocol version";
    case UMX_ERR_CORRUPTED:
      return "Corrupted shared memory state detected";
    case UMX_ERR_UNSUPPORTED:
      return "Operation unsupported in current build configuration";
    case UMX_ERR_IO:
      return "OS I/O or memory mapping error";
    default:
      return "Unknown UMX error";
  }
}

extern "C" void umx_set_log_hook(umx_log_fn fn, void *user_ctx) {
  g_log_state.ctx.store(user_ctx, std::memory_order_relaxed);
  g_log_state.fn.store(fn, std::memory_order_release);
}

namespace umx {
namespace detail {

void Log(umx_log_level_t level, const char *msg) noexcept {
  const umx_log_fn fn = g_log_state.fn.load(std::memory_order_acquire);
  if (fn && msg) {
    fn(level, msg, g_log_state.ctx.load(std::memory_order_relaxed));
  }
}

}  // namespace detail
}  // namespace umx
