#pragma once

#include <uevent/uevent.h>

#include <atomic>
#include <cstddef>
#include <new>
#include <utility>

namespace uevent {
namespace base {

/// Pluggable allocator wrapper for uevent core (default: ::operator new/delete).
/// Allows RTOS applications to inject deterministic static/pool allocators via
/// uevent_set_allocator() (or orb_set_allocator() when using uORB).
class Allocator {
 public:
  static uevent_err Set(uevent_alloc_fn alloc_fn, uevent_free_fn free_fn) {
    if ((alloc_fn == nullptr) != (free_fn == nullptr)) {
      return UEVENT_ERR_INVALID;
    }
    alloc_fn_.store(alloc_fn, std::memory_order_release);
    free_fn_.store(free_fn, std::memory_order_release);
    return UEVENT_OK;
  }

  static void *Alloc(size_t size) {
    const uevent_alloc_fn fn = alloc_fn_.load(std::memory_order_acquire);
    if (fn) {
      return fn(size);
    }
    return ::operator new(size, std::nothrow);
  }

  static void Free(void *ptr) {
    if (!ptr) return;
    const uevent_free_fn fn = free_fn_.load(std::memory_order_acquire);
    if (fn) {
      fn(ptr);
      return;
    }
    ::operator delete(ptr);
  }

  template <typename T, typename... Args>
  static T *New(Args &&...args) {
    void *mem = Alloc(sizeof(T));
    if (!mem) return nullptr;
#if defined(__cpp_exceptions)
    try {
      return new (mem) T(std::forward<Args>(args)...);
    } catch (...) {
      Free(mem);
      throw;
    }
#else
    return new (mem) T(std::forward<Args>(args)...);
#endif
  }

  template <typename T>
  static void Delete(T *ptr) {
    if (!ptr) return;
    ptr->~T();
    Free(ptr);
  }

 private:
  static std::atomic<uevent_alloc_fn> alloc_fn_;
  static std::atomic<uevent_free_fn> free_fn_;
};

}  // namespace base
}  // namespace uevent
