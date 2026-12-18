cmake_minimum_required(VERSION 3.5)

# Set cmake_policies
include(cmake/policy.cmake)
use_cmake_policy()

project(uorb VERSION 0.6.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(UORB_IS_TOP_LEVEL OFF)
if (CMAKE_CURRENT_SOURCE_DIR STREQUAL CMAKE_SOURCE_DIR)
    set(UORB_IS_TOP_LEVEL ON)
endif ()

option(UORB_BUILD_EXAMPLES "Build examples" OFF)
option(UORB_BUILD_TESTS "Build tests" OFF)
option(UORB_INSTALL "Generate install target and CMake/pkg-config package files" ${UORB_IS_TOP_LEVEL})

# Generate git version info
include(cmake/git_version.cmake)
set_git_version(UORB_GIT_TAG)
message(STATUS "uORB version: ${PROJECT_VERSION} (${UORB_GIT_TAG}), install=${UORB_INSTALL}")

include(GNUInstallDirs)
include(CMakePackageConfigHelpers)
find_package(Threads REQUIRED)

add_compile_options(-Wextra -Wall)

# =============================================================================
# Library 1: uevent (generic event/wait primitive, independent of uORB)
# =============================================================================
add_subdirectory(components/uevent)

# =============================================================================
# Library 2: uorb (pub/sub + bytes stream + EventLoop/AsyncDispatcher built on uevent)
# =============================================================================
add_library(uorb STATIC
        src/async_dispatcher.cc
        src/device_master.cc
        src/device_node.cc
        src/uorb.cc
        )
add_library(uorb::uorb ALIAS uorb)
target_include_directories(uorb
        PUBLIC
            $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
            $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
        PRIVATE
            ${CMAKE_CURRENT_SOURCE_DIR}/src
        )
target_compile_definitions(uorb PRIVATE UORB_GIT_TAG="${UORB_GIT_TAG}")
target_link_libraries(uorb PUBLIC uevent PRIVATE Threads::Threads)

# =============================================================================
# Install Rules (enabled by default for top-level builds, OFF for add_subdirectory)
# =============================================================================
if (UORB_INSTALL)
    install(TARGETS uorb uevent
            EXPORT uorbTargets
            ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
            LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
            )
    install(EXPORT uorbTargets
            FILE uorbTargets.cmake
            NAMESPACE uorb::
            DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/uorb
            )
    configure_package_config_file(
            cmake/uorbConfig.cmake.in
            ${CMAKE_CURRENT_BINARY_DIR}/uorbConfig.cmake
            INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/uorb
            )
    write_basic_package_version_file(
            ${CMAKE_CURRENT_BINARY_DIR}/uorbConfigVersion.cmake
            VERSION ${PROJECT_VERSION}
            COMPATIBILITY SameMajorVersion
            )
    install(FILES
            ${CMAKE_CURRENT_BINARY_DIR}/uorbConfig.cmake
            ${CMAKE_CURRENT_BINARY_DIR}/uorbConfigVersion.cmake
            DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/uorb
            )
    install(DIRECTORY include/uorb DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
    install(DIRECTORY components/uevent/include/uevent DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})

    if (IS_ABSOLUTE "${CMAKE_INSTALL_LIBDIR}")
        set(UORB_PC_PREFIX "${CMAKE_INSTALL_PREFIX}")
        set(UORB_PC_LIBDIR "${CMAKE_INSTALL_LIBDIR}")
    else ()
        file(RELATIVE_PATH _uorb_pc_rel "/${CMAKE_INSTALL_LIBDIR}/pkgconfig" "/")
        string(REGEX REPLACE "/$" "" _uorb_pc_rel "${_uorb_pc_rel}")
        set(UORB_PC_PREFIX "\${pcfiledir}/${_uorb_pc_rel}")
        set(UORB_PC_LIBDIR "\${prefix}/${CMAKE_INSTALL_LIBDIR}")
    endif ()
    if (IS_ABSOLUTE "${CMAKE_INSTALL_INCLUDEDIR}")
        set(UORB_PC_INCLUDEDIR "${CMAKE_INSTALL_INCLUDEDIR}")
    else ()
        set(UORB_PC_INCLUDEDIR "\${prefix}/${CMAKE_INSTALL_INCLUDEDIR}")
    endif ()

    set(UORB_PC_LIBS_PRIVATE "-pthread")
    configure_file(
            cmake/uorb.pc.in
            ${CMAKE_CURRENT_BINARY_DIR}/uorb.pc
            @ONLY
            )
    install(FILES
            ${CMAKE_CURRENT_BINARY_DIR}/uorb.pc
            DESTINATION ${CMAKE_INSTALL_LIBDIR}/pkgconfig
            )
endif ()

# =============================================================================
# Examples
# =============================================================================
if (UORB_BUILD_EXAMPLES)
    add_subdirectory(tools/uorb_tcp_topic_listener_lib)
    add_subdirectory(examples)
endif ()

# =============================================================================
# Tests
# =============================================================================
if (UORB_BUILD_TESTS)
    include(cmake/googletest.cmake)
    enable_testing()

    # Unified test executable (uorb core, uevent, bytes stream, and EventLoop/AsyncDispatcher tests)
    add_subdirectory(tests)
endif ()
