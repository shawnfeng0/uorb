cmake_minimum_required(VERSION 3.10)
project(umx_pal LANGUAGES C CXX)

add_library(umx_pal STATIC
    src/pal_posix.cc
)

target_include_directories(umx_pal
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
)

target_compile_options(umx_pal
    PRIVATE
        $<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions -fno-rtti>
        -Wall -Wextra
)

find_package(Threads REQUIRED)
target_link_libraries(umx_pal PUBLIC Threads::Threads)
