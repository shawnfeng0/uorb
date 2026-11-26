cmake_minimum_required(VERSION 3.5)
project(umx_ev C CXX)

# umx_ev library - generic event loop, independent of uORB
add_library(umx_ev STATIC
    src/umx_ev.cc
    src/umx_ev_source.cc
)

target_include_directories(umx_ev
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src
)
