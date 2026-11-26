cmake_minimum_required(VERSION 3.5)

# Set cmake_policies
include(cmake/policy.cmake)
use_cmake_policy()

project(umx)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(UMX_BUILD_EXAMPLES "Build examples" OFF)
option(UMX_BUILD_TESTS "Build tests" OFF)

# Generate git version info
include(cmake/git_version.cmake)
set_git_version(UMX_GIT_TAG)
message(STATUS "UMX version: ${UMX_GIT_TAG}")

add_compile_options(-Wextra -Wall)

# =============================================================================
# Library 1: umx_ev (generic event/wait primitive, independent of UMX)
# =============================================================================
add_subdirectory(components/umx_ev)

# =============================================================================
# Library 2: umx (pub/sub + EventLoop/AsyncDispatcher built on umx_ev)
# =============================================================================
add_library(umx STATIC
        src/async_dispatcher.cc
        src/device_master.cc
        src/device_node.cc
        src/umx.cc
        )
target_include_directories(umx PUBLIC include)
target_include_directories(umx PRIVATE src)
target_compile_definitions(umx PRIVATE UMX_GIT_TAG="${UMX_GIT_TAG}")
target_link_libraries(umx PUBLIC umx_ev PRIVATE pthread)

# =============================================================================
# Install (disabled for embedded builds)
# =============================================================================
# install(TARGETS umx_ev umx
#         ARCHIVE DESTINATION lib)
# install(DIRECTORY components/umx_ev/include/umx_ev DESTINATION include)
# install(DIRECTORY include/umx DESTINATION include)

# =============================================================================
# Examples
# =============================================================================
if (UMX_BUILD_EXAMPLES)
    add_subdirectory(tools/umx_tcp_topic_listener_lib)
    add_subdirectory(examples)
endif ()

# =============================================================================
# Tests
# =============================================================================
if (UMX_BUILD_TESTS)
    include(cmake/googletest.cmake)
    enable_testing()

    # Unified test executable (umx core and umx_ev tests)
    add_subdirectory(tests)
endif ()
