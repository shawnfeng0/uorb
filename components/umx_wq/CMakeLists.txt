add_library(umx_wq STATIC
    src/work_queue.cc
)
target_include_directories(umx_wq
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
)
target_compile_options(umx_wq
    PRIVATE
        $<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions -fno-rtti>
        -Wall -Wextra -Wshadow
)
target_link_libraries(umx_wq PUBLIC umx_pal)
