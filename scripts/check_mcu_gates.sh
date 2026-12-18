#!/usr/bin/env bash
# Cortex-M3 -Os embedded build, archive size, and forbidden symbol gate checker
# for uorb + uevent (verifies 0 __atomic_*_8 and 0 __cxa_guard_* dependencies).
set -euo pipefail

UORB_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

for tool in arm-none-eabi-g++ arm-none-eabi-gcc arm-none-eabi-ar arm-none-eabi-size arm-none-eabi-nm arm-none-eabi-objdump; do
  if ! command -v "${tool}" >/dev/null 2>&1; then
    echo "[FAIL] Required toolchain binary not found: ${tool}" >&2
    exit 1
  fi
done

TMPDIR="$(mktemp -d)"
trap 'rm -rf "${TMPDIR}"' EXIT
STUB_DIR="${TMPDIR}/posix_stub"
mkdir -p "${STUB_DIR}"

cat > "${STUB_DIR}/errno.h" <<'EOF'
#pragma once
#include_next <errno.h>
#ifndef EINTR
#define EINTR 4
#endif
#ifndef ETIMEDOUT
#define ETIMEDOUT 110
#endif
EOF

cat > "${STUB_DIR}/unistd.h" <<'EOF'
#pragma once
#include_next <unistd.h>
#ifndef _POSIX_THREADS
#define _POSIX_THREADS 200809L
#endif
#ifndef _POSIX_THREAD_PRIO_INHERIT
#define _POSIX_THREAD_PRIO_INHERIT 200809L
#endif
EOF

cat > "${STUB_DIR}/sched.h" <<'EOF'
#pragma once
#ifdef __cplusplus
extern "C" {
#endif
struct sched_param { int sched_priority; };
#define SCHED_OTHER 0
#define SCHED_FIFO  1
#define SCHED_RR    2
int sched_yield(void);
#ifdef __cplusplus
}
#endif
EOF

cat > "${STUB_DIR}/time.h" <<'EOF'
#pragma once
#include_next <time.h>
#include <stdint.h>
#ifndef CLOCK_MONOTONIC
#define CLOCK_MONOTONIC 1
#endif
#ifndef _CLOCKID_T_DECLARED
typedef int clockid_t;
#define _CLOCKID_T_DECLARED
#endif
#ifdef __cplusplus
extern "C" {
#endif
int clock_gettime(clockid_t clk_id, struct timespec *tp);
int nanosleep(const struct timespec *req, struct timespec *rem);
#ifdef __cplusplus
}
#endif
EOF

cat > "${STUB_DIR}/pthread.h" <<'EOF'
#pragma once
#include <stdint.h>
#include <time.h>
#include <sched.h>
#ifdef __cplusplus
extern "C" {
#endif
#ifndef PTHREAD_PRIO_NONE
#define PTHREAD_PRIO_NONE 0
#endif
#ifndef PTHREAD_PRIO_INHERIT
#define PTHREAD_PRIO_INHERIT 1
#endif
#ifndef PTHREAD_EXPLICIT_SCHED
#define PTHREAD_EXPLICIT_SCHED 1
#endif
typedef struct { uint32_t _raw[7]; } pthread_once_t;
#define PTHREAD_ONCE_INIT {{0u, 0u, 0u, 0u, 0u, 0u, 0u}}
typedef struct { uint32_t _raw[6]; } pthread_mutex_t;
typedef struct { uint32_t _raw[1]; } pthread_mutexattr_t;
typedef struct { uint32_t _raw[6]; } pthread_cond_t;
typedef struct { uint32_t _raw[2]; } pthread_condattr_t;
typedef uint32_t pthread_t;
typedef struct { uint32_t _raw[4]; } pthread_attr_t;
int pthread_once(pthread_once_t *once_control, void (*init_routine)(void));
int pthread_mutexattr_init(pthread_mutexattr_t *attr);
int pthread_mutexattr_destroy(pthread_mutexattr_t *attr);
int pthread_mutexattr_setprotocol(pthread_mutexattr_t *attr, int protocol);
int pthread_mutex_init(pthread_mutex_t *mutex, const pthread_mutexattr_t *attr);
int pthread_mutex_destroy(pthread_mutex_t *mutex);
int pthread_mutex_lock(pthread_mutex_t *mutex);
int pthread_mutex_trylock(pthread_mutex_t *mutex);
int pthread_mutex_unlock(pthread_mutex_t *mutex);
int pthread_condattr_init(pthread_condattr_t *attr);
int pthread_condattr_destroy(pthread_condattr_t *attr);
int pthread_condattr_setclock(pthread_condattr_t *attr, clockid_t clock_id);
int pthread_cond_init(pthread_cond_t *cond, const pthread_condattr_t *attr);
int pthread_cond_destroy(pthread_cond_t *cond);
int pthread_cond_wait(pthread_cond_t *cond, pthread_mutex_t *mutex);
int pthread_cond_timedwait(pthread_cond_t *cond, pthread_mutex_t *mutex, const struct timespec *abstime);
int pthread_cond_signal(pthread_cond_t *cond);
int pthread_cond_broadcast(pthread_cond_t *cond);
int pthread_attr_init(pthread_attr_t *attr);
int pthread_attr_destroy(pthread_attr_t *attr);
int pthread_attr_setstacksize(pthread_attr_t *attr, size_t stacksize);
int pthread_attr_setinheritsched(pthread_attr_t *attr, int inheritsched);
int pthread_attr_setschedpolicy(pthread_attr_t *attr, int policy);
int pthread_attr_setschedparam(pthread_attr_t *attr, const struct sched_param *param);
int pthread_create(pthread_t *thread, const pthread_attr_t *attr, void *(*start_routine)(void *), void *arg);
int pthread_join(pthread_t thread, void **retval);
pthread_t pthread_self(void);
int pthread_equal(pthread_t t1, pthread_t t2);
int pthread_setname_np(pthread_t thread, const char *name);
#ifdef __cplusplus
}
#endif
EOF

CXX_FLAGS=(
  -mcpu=cortex-m3 -mthumb -mabi=aapcs -Os -std=c++14
  -fno-exceptions -fno-rtti -fno-threadsafe-statics -fno-use-cxa-atexit
  -ffunction-sections -fdata-sections
  -Wall -Wextra -Werror
  -DUORB_GIT_TAG=\"mcu-gate\"
  -DUORB_ENABLE_PI_MUTEX=1
  -isystem "${STUB_DIR}"
  -I"${UORB_ROOT}/include"
  -I"${UORB_ROOT}/src"
  -I"${UORB_ROOT}/components/uevent/include"
  -I"${UORB_ROOT}/components/uevent/src"
)

C_FLAGS=(
  -mcpu=cortex-m3 -mthumb -mabi=aapcs -Os -std=c11
  -ffunction-sections -fdata-sections
  -Wall -Wextra -Werror
  -isystem "${STUB_DIR}"
  -I"${UORB_ROOT}/include"
  -I"${UORB_ROOT}/components/uevent/include"
)

UORB_SRCS=(
  "${UORB_ROOT}/src/device_master.cc"
  "${UORB_ROOT}/src/device_node.cc"
  "${UORB_ROOT}/src/uorb.cc"
  "${UORB_ROOT}/src/async_dispatcher.cc"
)

UEVENT_SRCS=(
  "${UORB_ROOT}/components/uevent/src/uevent.cc"
  "${UORB_ROOT}/components/uevent/src/uevent_source.cc"
)

UORB_OBJS=()
for src in "${UORB_SRCS[@]}"; do
  obj="${TMPDIR}/$(basename "${src}" .cc).o"
  arm-none-eabi-g++ "${CXX_FLAGS[@]}" -c "${src}" -o "${obj}"
  UORB_OBJS+=("${obj}")
done

UEVENT_OBJS=()
for src in "${UEVENT_SRCS[@]}"; do
  obj="${TMPDIR}/$(basename "${src}" .cc).o"
  arm-none-eabi-g++ "${CXX_FLAGS[@]}" -c "${src}" -o "${obj}"
  UEVENT_OBJS+=("${obj}")
done

arm-none-eabi-ar rcs "${TMPDIR}/libuorb.a" "${UORB_OBJS[@]}"
arm-none-eabi-ar rcs "${TMPDIR}/libuevent.a" "${UEVENT_OBJS[@]}"

echo "=== [MCU Gate 1] Cortex-M3 -Os Per-Object & Archive Size ==="
arm-none-eabi-size -B "${UORB_OBJS[@]}" "${UEVENT_OBJS[@]}"
echo "--- libuorb.a ---"
arm-none-eabi-size -B "${TMPDIR}/libuorb.a" | awk 'NR>1 {t+=$1; d+=$2; b+=$3} END {printf "libuorb.a:   text=%d data=%d bss=%d text+data=%d\n", t, d, b, t+d}'
echo "--- libuevent.a ---"
arm-none-eabi-size -B "${TMPDIR}/libuevent.a" | awk 'NR>1 {t+=$1; d+=$2; b+=$3} END {printf "libuevent.a: text=%d data=%d bss=%d text+data=%d\n", t, d, b, t+d}'
echo "--- combined ---"
arm-none-eabi-size -B "${UORB_OBJS[@]}" "${UEVENT_OBJS[@]}" | awk 'NR>1 {t+=$1; d+=$2; b+=$3} END {printf "combined:    text=%d data=%d bss=%d text+data=%d\n", t, d, b, t+d}'

echo "=== [MCU Gate 2] Undefined __atomic_*_8, __cxa_guard_* & Zero .init_array Check ==="
ALL_OBJS=("${UORB_OBJS[@]}" "${UEVENT_OBJS[@]}")
if arm-none-eabi-nm -u "${ALL_OBJS[@]}" | grep -E '(__atomic_.*_8|__cxa_guard_)'; then
  echo "[FAIL] Forbidden symbol (__atomic_*_8 or __cxa_guard_*) detected in Cortex-M3 build!" >&2
  exit 1
fi
if arm-none-eabi-objdump -h "${ALL_OBJS[@]}" | grep -E '\.(init_array|fini_array|ctors|dtors)'; then
  echo "[FAIL] Unexpected static constructor/destructor section (.init_array/.fini_array/.ctors/.dtors) in Cortex-M3 library objects!" >&2
  exit 1
fi
echo "[PASS] 0 __atomic_*_8, 0 __cxa_guard_*, and 0 .init_array/.fini_array sections in Cortex-M3 uorb + uevent objects."

echo "=== [MCU Gate 3] Topic .rodata/.bss Placement & C11 Consumer Check ==="
cat > "${TMPDIR}/topic_def.cc" <<'EOF'
#include <uorb/uorb.h>
struct topic_default_s { uint64_t ts; int32_t val; };
struct topic_single_s { uint64_t ts; int32_t val; };
ORB_DECLARE(topic_default, topic_default_s);
ORB_DECLARE(topic_single, topic_single_s);
ORB_DECLARE_BYTES(topic_bytes);
ORB_DEFINE(topic_default, struct topic_default_s, 1);
ORB_DEFINE(topic_single, struct topic_single_s, 0, "", 1, ORB_DURABILITY_DURABLE, 1);
ORB_DEFINE_BYTES(topic_bytes, 256, ORB_DURABILITY_DURABLE, 1);
EOF

cat > "${TMPDIR}/topic_c_use.c" <<'EOF'
#include <uevent/uevent.h>
#include <uorb/uorb.h>
struct topic_default_s { uint64_t ts; int32_t val; };
struct topic_single_s { uint64_t ts; int32_t val; };
ORB_DECLARE(topic_default, struct topic_default_s);
ORB_DECLARE(topic_single, struct topic_single_s);
ORB_DECLARE_BYTES(topic_bytes);
uint32_t read_c_meta(void) {
  uevent_alloc_fn a = NULL;
  uevent_free_fn f = NULL;
  (void)uevent_set_allocator(a, f);
  return (uint32_t)ORB_ID(topic_default)->o_max_instances +
         (uint32_t)ORB_ID(topic_single)->o_max_instances +
         orb_meta_bytes_capacity(ORB_ID(topic_bytes));
}
EOF

arm-none-eabi-g++ "${CXX_FLAGS[@]}" -c "${TMPDIR}/topic_def.cc" -o "${TMPDIR}/topic_def.o"
arm-none-eabi-gcc "${C_FLAGS[@]}" -c "${TMPDIR}/topic_c_use.c" -o "${TMPDIR}/topic_c_use.o"
arm-none-eabi-size -B "${TMPDIR}/topic_def.o" "${TMPDIR}/topic_c_use.o"

TOPIC_DATA_BSS="$(arm-none-eabi-size -B "${TMPDIR}/topic_def.o" | awk 'NR==2 {print $2 ":" $3}')"
if [ "${TOPIC_DATA_BSS}" != "0:24" ]; then
  echo "[FAIL] Expected topic_def.o data:bss == 0:24, got ${TOPIC_DATA_BSS}" >&2
  arm-none-eabi-objdump -h "${TMPDIR}/topic_def.o" >&2
  exit 1
fi
if arm-none-eabi-objdump -h "${TMPDIR}/topic_def.o" | grep -q '\.init_array'; then
  echo "[FAIL] Unexpected .init_array static constructor in topic_def.o" >&2
  exit 1
fi
if arm-none-eabi-nm -u "${TMPDIR}/topic_def.o" "${TMPDIR}/topic_c_use.o" | grep -E '(__atomic_.*_8|__cxa_guard_)'; then
  echo "[FAIL] Forbidden symbol in topic_def.o / topic_c_use.o!" >&2
  exit 1
fi
echo "[PASS] topic_def.o places fixed + bytes orb_metadata strictly in .rodata (data=0, bss=24, no .init_array)."

echo "=== [MCU Gate 4] Secondary libuorb.a (-DUORB_ENABLE_PUBLISH_TIMESTAMP=1) ==="
UORB_TS_OBJS=()
for src in "${UORB_SRCS[@]}"; do
  obj="${TMPDIR}/ts1_$(basename "${src}" .cc).o"
  arm-none-eabi-g++ "${CXX_FLAGS[@]}" -DUORB_ENABLE_PUBLISH_TIMESTAMP=1 -c "${src}" -o "${obj}"
  UORB_TS_OBJS+=("${obj}")
done
arm-none-eabi-ar rcs "${TMPDIR}/libuorb_ts1.a" "${UORB_TS_OBJS[@]}"
arm-none-eabi-size -B "${TMPDIR}/libuorb_ts1.a" | awk 'NR>1 {t+=$1; d+=$2; b+=$3} END {printf "libuorb.a (TS=1): text=%d data=%d bss=%d text+data=%d\n", t, d, b, t+d}'
if arm-none-eabi-nm -u "${UORB_TS_OBJS[@]}" | grep -E '(__atomic_.*_8|__cxa_guard_)'; then
  echo "[FAIL] Forbidden symbol in Cortex-M3 TS=1 objects!" >&2
  exit 1
fi
if arm-none-eabi-objdump -h "${UORB_TS_OBJS[@]}" | grep -E '\.(init_array|fini_array|ctors|dtors)'; then
  echo "[FAIL] Unexpected static constructor/destructor section in Cortex-M3 TS=1 objects!" >&2
  exit 1
fi
echo "[PASS] 0 __atomic_*_8, 0 __cxa_guard_*, and 0 .init_array/.fini_array sections in Cortex-M3 TS=1 objects."
