#pragma once

#include <umx/umx.h>

#include <atomic>
#include <cstddef>
#include <new>
#include <utility>

namespace umx {
namespace base {

/// Pluggable allocator wrapper for UMX core (default: ::operator new/delete).
/// Allows RTOS applications to inject deterministic static/pool allocators via
/// umx_set_allocator().
class Allocator {
 public:
  static umx_err Set(umx_alloc_fn alloc_fn, umx_free_fn free_fn) {
    if ((alloc_fn == nullptr) != (free_fn == nullptr)) {
      return UMX_ERR_INVALID;
    }
    alloc_fn_.store(alloc_fn, std::memory_order_release);
    free_fn_.store(free_fn, std::memory_order_release);
    return UMX_OK;
  }

  static void *Alloc(size_t size) {
    const umx_alloc_fn fn = alloc_fn_.load(std::memory_order_acquire);
    if (fn) {
      return fn(size);
    }
    return ::operator new(size, std::nothrow);
  }

  static void Free(void *ptr) {
    if (!ptr) return;
    const umx_free_fn fn = free_fn_.load(std::memory_order_acquire);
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
    return new (mem) T(std::forward<Args>(args)...);
  }

  template <typename T>
  static void Delete(T *ptr) {
    if (!ptr) return;
    ptr->~T();
    Free(ptr);
  }

 private:
  static std::atomic<umx_alloc_fn> alloc_fn_;
  static std::atomic<umx_free_fn> free_fn_;
};

}  // namespace base
}  // namespace umx
