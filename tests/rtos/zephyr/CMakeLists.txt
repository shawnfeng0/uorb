cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(umx_zephyr_smoke LANGUAGES C CXX)

set(UMX_ROOT "${CMAKE_CURRENT_LIST_DIR}/../../..")

target_compile_options(app PRIVATE
    $<$<COMPILE_LANGUAGE:CXX>:-std=c++14 -fno-exceptions -fno-rtti>
    -Wall -Wextra
)

target_compile_definitions(app PRIVATE UMX_ENABLE_SHM=0)

target_include_directories(app PRIVATE
    "${UMX_ROOT}/include"
    "${UMX_ROOT}/src"
    "${UMX_ROOT}/components/umx_pal/include"
    "${UMX_ROOT}/components/umx_ev/include"
    "${UMX_ROOT}/components/umx_ev/src"
    "${UMX_ROOT}/components/umx_link/include"
    "${UMX_ROOT}/components/umx_wq/include"
)

target_sources(app PRIVATE
    "${UMX_ROOT}/components/umx_pal/src/pal_posix.cc"
    "${UMX_ROOT}/components/umx_ev/src/umx_ev.cc"
    "${UMX_ROOT}/components/umx_ev/src/umx_ev_source.cc"
    "${UMX_ROOT}/components/umx_link/src/codec.cc"
    "${UMX_ROOT}/components/umx_link/src/bridge.cc"
    "${UMX_ROOT}/components/umx_wq/src/work_queue.cc"
    "${UMX_ROOT}/src/core/types.cc"
    "${UMX_ROOT}/src/core/region.cc"
    "${UMX_ROOT}/src/core/wake.cc"
    "${UMX_ROOT}/src/core/inline_ring.cc"
    "${UMX_ROOT}/src/core/zero_copy_ring.cc"
    "${UMX_ROOT}/src/core/frame_pool.cc"
    "${UMX_ROOT}/src/core/node.cc"
    "${UMX_ROOT}/src/core/event_loop.cc"
    "${UMX_ROOT}/src/api/umx_c.cc"
    "${UMX_ROOT}/tests/rtos/umx_rtos_smoke.cc"
)
