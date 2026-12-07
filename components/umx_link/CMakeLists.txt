set(UMX_LINK_SOURCES
    src/codec.cc
    src/bridge.cc
)

if (UMX_ENABLE_SHM)
    list(APPEND UMX_LINK_SOURCES src/posix_transports.cc)
endif ()

add_library(umx_link STATIC ${UMX_LINK_SOURCES})
target_include_directories(umx_link
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
)
target_compile_options(umx_link
    PRIVATE
        $<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions -fno-rtti>
        -Wall -Wextra -Wshadow
)
if (UMX_ENABLE_SHM)
    target_compile_definitions(umx_link PUBLIC UMX_LINK_ENABLE_POSIX=1)
else ()
    target_compile_definitions(umx_link PUBLIC UMX_LINK_ENABLE_POSIX=0)
endif ()
target_link_libraries(umx_link PUBLIC umx)
