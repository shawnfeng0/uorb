cmake_minimum_required(VERSION 3.10)
project(umx VERSION 0.1.0 LANGUAGES C CXX)

include(cmake/policy.cmake)
use_cmake_policy()

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(UMX_ENABLE_SHM "Enable cross-process POSIX shared memory transport" ON)
option(UMX_BUILD_TESTS "Build unit tests" OFF)
option(UMX_BUILD_EXAMPLES "Build examples" OFF)

include(cmake/git_version.cmake)
set_git_version(UMX_GIT_TAG)
message(STATUS "UMX version: ${PROJECT_VERSION} (${UMX_GIT_TAG}), SHM=${UMX_ENABLE_SHM}")

add_compile_options(-Wall -Wextra)

# =============================================================================
# L1: umx_pal (minimal portable platform abstraction: POSIX / RTOS)
# =============================================================================
add_subdirectory(components/umx_pal)

# =============================================================================
# L0: umx_ev (generic zero-thread event loop built on umx_pal)
# =============================================================================
add_subdirectory(components/umx_ev)

# =============================================================================
# Tests
# =============================================================================
if (UMX_BUILD_TESTS)
    include(cmake/googletest.cmake)
    enable_testing()

    add_executable(umx_test
        components/umx_pal/tests/pal_test.cc
        components/umx_ev/tests/umx_ev_test.cc
        components/umx_ev/tests/event_poll_internal_test.cc
    )
    target_include_directories(umx_test PRIVATE components/umx_ev/src)
    target_link_libraries(umx_test PRIVATE umx_ev umx_pal GTest::gtest_main)
    add_test(NAME umx_test COMMAND umx_test)
endif ()
