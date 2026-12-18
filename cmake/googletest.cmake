# Google Test
option(UORB_FORCE_LOCAL_GTEST "Build GoogleTest from local source instead of find_package(GTest)" OFF)

if (NOT UORB_FORCE_LOCAL_GTEST)
    find_package(GTest QUIET)
endif ()

if (NOT GTest_FOUND)
    if (EXISTS "/usr/src/googletest/CMakeLists.txt")
        set(BUILD_GMOCK OFF CACHE BOOL "" FORCE)
        set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
        add_subdirectory("/usr/src/googletest" "${CMAKE_BINARY_DIR}/_googletest" EXCLUDE_FROM_ALL)
        if (NOT TARGET GTest::gtest_main)
            add_library(GTest::gtest_main ALIAS gtest_main)
        endif ()
    else ()
        include(FetchContent)
        FetchContent_Declare(
                googletest
                URL https://github.com/google/googletest/archive/refs/tags/v1.13.0.zip
        )
        # For Windows: Prevent overriding the parent project's compiler/linker settings
        set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
        FetchContent_MakeAvailable(googletest)
    endif ()
endif ()
