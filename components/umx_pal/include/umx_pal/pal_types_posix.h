/**
 * @file pal_types_posix.h
 * Native POSIX storage types for umx_pal.
 *
 * Kept minimal so Mutex and CondVar require zero heap allocation and zero
 * fixed-buffer size guessing across Linux, macOS, NuttX, and Zephyr POSIX.
 */

#pragma once

#include <pthread.h>

namespace umx {
namespace pal {
namespace detail {

struct NativeMutexStorage {
  pthread_mutex_t handle;
};

struct NativeCondVarStorage {
  pthread_cond_t handle;
};

struct NativeThreadStorage {
  pthread_t handle;
};

}  // namespace detail
}  // namespace pal
}  // namespace umx
