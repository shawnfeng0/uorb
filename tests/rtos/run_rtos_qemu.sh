#!/usr/bin/env bash
# Runs UMX RTOS POSIX smoke suites on QEMU ARM Cortex-M3 (64 KB SRAM)
# for both Zephyr OS and Apache NuttX inside the linux-dev VM.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
UMX_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"
RTOS_ROOT="${RTOS_ROOT:-$HOME/rtos}"
BUILD_ROOT="${BUILD_ROOT:-$HOME/build}"

echo ">>> [1/2] Zephyr OS (qemu_cortex_m3, C++14 -fno-exceptions -fno-rtti) <<<"
(
  # shellcheck disable=SC1091
  source "${RTOS_ROOT}/zephyr-venv/bin/activate"
  export ZEPHYR_BASE="${RTOS_ROOT}/zephyrproject/zephyr"
  export ZEPHYR_TOOLCHAIN_VARIANT=gnuarmemb
  export GNUARMEMB_TOOLCHAIN_PATH=/usr

  west build -p auto -b qemu_cortex_m3 -d "${BUILD_ROOT}/umx_zephyr_m3" \
    "${UMX_ROOT}/tests/rtos/zephyr"

  rm -f "${BUILD_ROOT}/umx_zephyr_m3/qemu.out"
  timeout 15s qemu-system-arm -M lm3s6965evb -cpu cortex-m3 \
    -display none -no-reboot \
    -serial "file:${BUILD_ROOT}/umx_zephyr_m3/qemu.out" \
    -kernel "${BUILD_ROOT}/umx_zephyr_m3/zephyr/zephyr.elf" </dev/null || true
  cat "${BUILD_ROOT}/umx_zephyr_m3/qemu.out"
  grep -q "UMX_RTOS_ALL_PASS (Zephyr)" "${BUILD_ROOT}/umx_zephyr_m3/qemu.out"
)

echo ">>> [2/2] Apache NuttX (lm3s6965-ek Cortex-M3, zero-intrusion out-of-tree link) <<<"
(
  NUTTX="${RTOS_ROOT}/nuttxspace/nuttx"
  BDIR="${BUILD_ROOT}/umx_nuttx_m3"
  rm -rf "${BDIR}" && mkdir -p "${BDIR}"

  CXX_FLAGS=(
    -mcpu=cortex-m3 -mthumb -mabi=aapcs -Os -ffunction-sections -fdata-sections
    -std=c++14 -fno-exceptions -fno-rtti -fno-use-cxa-atexit -Wall -Wextra -Wshadow
    -D__NuttX__ -DUMX_RTOS_NUTTX=1 -DUMX_ENABLE_SHM=0
    -isystem "${NUTTX}/include"
    -I"${UMX_ROOT}/include"
    -I"${UMX_ROOT}/src"
    -I"${UMX_ROOT}/components/umx_pal/include"
    -I"${UMX_ROOT}/components/umx_ev/include"
    -I"${UMX_ROOT}/components/umx_ev/src"
    -I"${UMX_ROOT}/components/umx_link/include"
    -I"${UMX_ROOT}/components/umx_wq/include"
  )

  arm-none-eabi-g++ "${CXX_FLAGS[@]}" -c "${UMX_ROOT}/components/umx_pal/src/pal_posix.cc" -o "${BDIR}/pal_posix.o"
  arm-none-eabi-g++ "${CXX_FLAGS[@]}" -c "${UMX_ROOT}/components/umx_ev/src/umx_ev.cc" -o "${BDIR}/umx_ev.o"
  arm-none-eabi-g++ "${CXX_FLAGS[@]}" -c "${UMX_ROOT}/components/umx_ev/src/umx_ev_source.cc" -o "${BDIR}/umx_ev_source.o"
  arm-none-eabi-g++ "${CXX_FLAGS[@]}" -c "${UMX_ROOT}/components/umx_link/src/codec.cc" -o "${BDIR}/umx_link_codec.o"
  arm-none-eabi-g++ "${CXX_FLAGS[@]}" -c "${UMX_ROOT}/components/umx_link/src/bridge.cc" -o "${BDIR}/umx_link_bridge.o"
  arm-none-eabi-g++ "${CXX_FLAGS[@]}" -c "${UMX_ROOT}/components/umx_wq/src/work_queue.cc" -o "${BDIR}/umx_wq.o"
  arm-none-eabi-g++ "${CXX_FLAGS[@]}" -c "${UMX_ROOT}/src/core/types.cc" -o "${BDIR}/types.o"
  arm-none-eabi-g++ "${CXX_FLAGS[@]}" -c "${UMX_ROOT}/src/core/region.cc" -o "${BDIR}/region.o"
  arm-none-eabi-g++ "${CXX_FLAGS[@]}" -c "${UMX_ROOT}/src/core/wake.cc" -o "${BDIR}/wake.o"
  arm-none-eabi-g++ "${CXX_FLAGS[@]}" -c "${UMX_ROOT}/src/core/inline_ring.cc" -o "${BDIR}/inline_ring.o"
  arm-none-eabi-g++ "${CXX_FLAGS[@]}" -c "${UMX_ROOT}/src/core/zero_copy_ring.cc" -o "${BDIR}/zero_copy_ring.o"
  arm-none-eabi-g++ "${CXX_FLAGS[@]}" -c "${UMX_ROOT}/src/core/frame_pool.cc" -o "${BDIR}/frame_pool.o"
  arm-none-eabi-g++ "${CXX_FLAGS[@]}" -c "${UMX_ROOT}/src/core/node.cc" -o "${BDIR}/node.o"
  arm-none-eabi-g++ "${CXX_FLAGS[@]}" -c "${UMX_ROOT}/src/core/event_loop.cc" -o "${BDIR}/event_loop.o"
  arm-none-eabi-g++ "${CXX_FLAGS[@]}" -c "${UMX_ROOT}/src/api/umx_c.cc" -o "${BDIR}/umx_c.o"
  arm-none-eabi-g++ "${CXX_FLAGS[@]}" -c "${UMX_ROOT}/tests/rtos/umx_rtos_smoke.cc" -o "${BDIR}/umx_rtos_smoke.o"

  # Hard gate (REQ-NFR-04 / REQ-CORE-07): verify ZERO 64-bit atomic helper symbols on Cortex-M3!
  if arm-none-eabi-nm -u "${BDIR}"/*.o | grep -E '__atomic_.*_8\b'; then
    echo "[FAIL] Forbidden 64-bit __atomic_*_8 symbol detected in Cortex-M3 objects!"
    exit 1
  fi
  echo "[PASS] ARM Cortex-M3 0 __atomic_*_8 symbol gate passed!"
  arm-none-eabi-size "${BDIR}/pal_posix.o" "${BDIR}/types.o" "${BDIR}/region.o" \
    "${BDIR}/wake.o" "${BDIR}/inline_ring.o" "${BDIR}/zero_copy_ring.o"

  BOARD_LIB="$(find "${NUTTX}" -name "libboard.a" | head -n 1)"
  HEAD_OBJ="$(find "${NUTTX}/arch/arm/src" -maxdepth 1 -name "*vector*.o" | head -n 1)"
  LIBGCC="$(arm-none-eabi-g++ -mcpu=cortex-m3 -mthumb -print-libgcc-file-name)"
  LIBSTDCXX="$(arm-none-eabi-g++ -mcpu=cortex-m3 -mthumb -print-file-name=libstdc++.a)"
  LIBSUPCXX="$(arm-none-eabi-g++ -mcpu=cortex-m3 -mthumb -print-file-name=libsupc++.a)"

  arm-none-eabi-ld --entry=__start -nostdlib --gc-sections \
    -T"${NUTTX}/boards/arm/tiva/lm3s6965-ek/scripts/ld.script" \
    --defsym=zeroring_test_main=umx_smoke_main \
    "${HEAD_OBJ}" \
    "${BDIR}/pal_posix.o" "${BDIR}/umx_ev.o" "${BDIR}/umx_ev_source.o" \
    "${BDIR}/umx_link_codec.o" "${BDIR}/umx_link_bridge.o" "${BDIR}/umx_wq.o" \
    "${BDIR}/types.o" "${BDIR}/region.o" "${BDIR}/wake.o" "${BDIR}/inline_ring.o" \
    "${BDIR}/zero_copy_ring.o" "${BDIR}/frame_pool.o" "${BDIR}/node.o" "${BDIR}/event_loop.o" "${BDIR}/umx_c.o" \
    "${BDIR}/umx_rtos_smoke.o" \
    --start-group \
    "${BOARD_LIB}" \
    "${NUTTX}/staging/libsched.a" \
    "${NUTTX}/staging/libdrivers.a" \
    "${NUTTX}/staging/libboards.a" \
    "${NUTTX}/staging/libc.a" \
    "${NUTTX}/staging/libmm.a" \
    "${NUTTX}/staging/libarch.a" \
    "${NUTTX}/staging/libxx.a" \
    "${NUTTX}/staging/libfs.a" \
    "${NUTTX}/staging/libbinfmt.a" \
    "${NUTTX}/staging/libnet.a" \
    "${LIBSTDCXX}" "${LIBSUPCXX}" "${LIBGCC}" \
    --end-group \
    -o "${BDIR}/umx_nuttx.elf"

  arm-none-eabi-size "${BDIR}/umx_nuttx.elf"
  timeout 15s qemu-system-arm -M lm3s6965evb -cpu cortex-m3 \
    -display none -no-reboot \
    -serial "file:${BDIR}/qemu.out" \
    -kernel "${BDIR}/umx_nuttx.elf" </dev/null || true
  cat "${BDIR}/qemu.out"
  grep -q "UMX_RTOS_ALL_PASS (Apache NuttX)" "${BDIR}/qemu.out"
)

echo ">>> BOTH ZEPHYR & NUTTX CORTEX-M3 QEMU SUITES PASSED <<<"
