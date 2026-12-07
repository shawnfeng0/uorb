cmake_minimum_required(VERSION 3.10)
project(umx VERSION 0.2.0 LANGUAGES C CXX)

include(cmake/policy.cmake)
use_cmake_policy()

if (NOT DEFINED CMAKE_CXX_STANDARD)
    set(CMAKE_CXX_STANDARD 17)
endif ()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(UMX_ENABLE_SHM "Enable cross-process POSIX shared memory transport" ON)
option(UMX_BUILD_TESTS "Build unit tests" OFF)
option(UMX_BUILD_EXAMPLES "Build examples" OFF)
option(UMX_BUILD_TOOLS "Build SHM diagnostic CLI tools (requires UMX_ENABLE_SHM=ON)" ON)

include(cmake/git_version.cmake)
set_git_version(UMX_GIT_TAG)
message(STATUS "UMX version: ${PROJECT_VERSION} (${UMX_GIT_TAG}), SHM=${UMX_ENABLE_SHM}")

add_compile_options(-Wall -Wextra -Wshadow)

# =============================================================================
# L1: umx_pal (minimal portable platform abstraction: POSIX / RTOS)
# =============================================================================
add_subdirectory(components/umx_pal)

# =============================================================================
# L0: umx_ev (generic zero-thread event loop built on umx_pal)
# =============================================================================
add_subdirectory(components/umx_ev)

# =============================================================================
# L1-L3: umx core library
# =============================================================================
set(UMX_SOURCES
    src/core/types.cc
    src/core/region.cc
    src/core/wake.cc
    src/core/inline_ring.cc
    src/core/zero_copy_ring.cc
    src/core/frame_pool.cc
    src/core/node.cc
    src/core/event_loop.cc
    src/core/easy_runtime.cc
    src/api/umx_c.cc
)
if (UMX_ENABLE_SHM)
    list(APPEND UMX_SOURCES src/shm/shm_region.cc)
endif ()

add_library(umx STATIC ${UMX_SOURCES})
target_include_directories(umx
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src
)
target_compile_options(umx
    PRIVATE
        $<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions -fno-rtti>
        -Wall -Wextra
)
if (UMX_ENABLE_SHM)
    target_compile_definitions(umx PUBLIC UMX_ENABLE_SHM=1)
else ()
    target_compile_definitions(umx PUBLIC UMX_ENABLE_SHM=0)
endif ()
target_link_libraries(umx PUBLIC umx_ev umx_pal)

# =============================================================================
# Cross-Physical-Link Transport & Bridge (umx_link)
# =============================================================================
add_subdirectory(components/umx_link)

# =============================================================================
# Lightweight Zero-Heap WorkQueue for RTOS Tiered Scheduling (umx_wq)
# =============================================================================
add_subdirectory(components/umx_wq)

# =============================================================================
# Non-Intrusive SHM Diagnostic CLI Tool (umx-cli, REQ-CLI-01)
# =============================================================================
if (UMX_BUILD_TOOLS AND UMX_ENABLE_SHM)
    add_executable(umx-cli tools/umx_cli/main.cc)
    target_compile_options(umx-cli PRIVATE -fno-exceptions -fno-rtti)
    target_link_libraries(umx-cli PRIVATE umx)
endif ()

# =============================================================================
# Tests
# =============================================================================
if (UMX_BUILD_TESTS)
    include(cmake/googletest.cmake)
    enable_testing()

    set(UMX_TEST_SOURCES
        components/umx_pal/tests/pal_test.cc
        components/umx_ev/tests/umx_ev_test.cc
        components/umx_ev/tests/event_poll_internal_test.cc
        tests/region_test.cc
        tests/inline_ring_test.cc
        tests/zero_copy_ring_test.cc
        tests/frame_pool_test.cc
        tests/wake_test.cc
        tests/node_test.cc
        tests/event_loop_test.cc
        tests/v02_group_lifespan_test.cc
        tests/v02_kafka_hardening_test.cc
        tests/v02_serialization_test.cc
        tests/scenarios_test.cc
        components/umx_link/tests/umx_link_test.cc
        components/umx_wq/tests/umx_wq_test.cc
    )
    if (UMX_ENABLE_SHM)
        list(APPEND UMX_TEST_SOURCES tests/shm_region_test.cc)
        if (UMX_BUILD_TOOLS)
            list(APPEND UMX_TEST_SOURCES tests/cli_test.cc)
        endif ()
    endif ()

    add_executable(umx_test ${UMX_TEST_SOURCES})
    target_include_directories(umx_test PRIVATE components/umx_ev/src)
    target_link_libraries(umx_test PRIVATE umx umx_link umx_wq umx_ev umx_pal GTest::gtest_main)
    if (UMX_ENABLE_SHM AND UMX_BUILD_TOOLS)
        add_dependencies(umx_test umx-cli)
        target_compile_definitions(umx_test PRIVATE UMX_CLI_BIN_PATH="$<TARGET_FILE:umx-cli>")
    endif ()
    add_test(NAME umx_test COMMAND umx_test)

    # Pure C11 ABI verification target (strictly compiled with the C11 compiler).
    add_executable(umx_c_test tests/c_abi_test.c)
    set_target_properties(umx_c_test PROPERTIES
        C_STANDARD 11
        C_STANDARD_REQUIRED ON
        C_EXTENSIONS OFF
        LINKER_LANGUAGE CXX
    )
    target_compile_options(umx_c_test PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(umx_c_test PRIVATE umx)
    add_test(NAME umx_c_test COMMAND umx_c_test)
endif ()

# =============================================================================
# Examples & Benchmarks
# =============================================================================
if (UMX_BUILD_EXAMPLES)
    add_executable(example_basic_pubsub examples/basic_pubsub.cc)
    target_compile_options(example_basic_pubsub PRIVATE -fno-exceptions -fno-rtti)
    target_link_libraries(example_basic_pubsub PRIVATE umx)

    add_executable(example_zero_copy_bytes examples/zero_copy_bytes.cc)
    target_compile_options(example_zero_copy_bytes PRIVATE -fno-exceptions -fno-rtti)
    target_link_libraries(example_zero_copy_bytes PRIVATE umx)

    add_executable(example_c_api_demo examples/c_api_demo.c)
    set_target_properties(example_c_api_demo PROPERTIES
        C_STANDARD 11
        C_STANDARD_REQUIRED ON
        C_EXTENSIONS OFF
        LINKER_LANGUAGE CXX
    )
    target_compile_options(example_c_api_demo PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(example_c_api_demo PRIVATE umx)

    add_executable(umx_bench benchmarks/umx_bench.cc)
    target_link_libraries(umx_bench PRIVATE umx)

    # Mandatory end-to-end business scenario examples (REQ-SCENARIO-01..05)
    foreach (_scen
        scenario_01_log_collector
        scenario_02_mixed_pubsub
        scenario_03_mic_audio_fanout
        scenario_04_video_stream
        scenario_05_raw_image_frames
    )
        add_executable(example_${_scen} examples/scenarios/${_scen}.cc)
        target_compile_options(example_${_scen} PRIVATE -fno-exceptions -fno-rtti)
        target_link_libraries(example_${_scen} PRIVATE umx)
    endforeach ()
endif ()

# =============================================================================
# Install rules
# =============================================================================
include(GNUInstallDirs)
install(TARGETS umx umx_link umx_wq umx_ev umx_pal
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
)
if (UMX_BUILD_TOOLS AND UMX_ENABLE_SHM)
    install(TARGETS umx-cli RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
endif ()
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(DIRECTORY components/umx_pal/include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(DIRECTORY components/umx_ev/include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(DIRECTORY components/umx_link/include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(DIRECTORY components/umx_wq/include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
