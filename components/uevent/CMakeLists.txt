cmake_minimum_required(VERSION 3.5)
project(uevent C CXX)

include(GNUInstallDirs)

# uevent library - generic event loop, independent of uORB
add_library(uevent STATIC
    src/uevent.cc
    src/uevent_source.cc
)
add_library(uorb::uevent ALIAS uevent)

target_include_directories(uevent
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src
)
