cmake_minimum_required(VERSION 3.10)
project(umx_ev LANGUAGES C CXX)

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

target_compile_options(umx_ev
    PRIVATE
        $<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions -fno-rtti>
        -Wall -Wextra
)

target_link_libraries(umx_ev PUBLIC umx_pal)
