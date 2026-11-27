cmake_minimum_required(VERSION 3.10)

find_package(Threads REQUIRED)

add_executable(umx_ev_test
    umx_ev_test.cc
    event_poll_internal_test.cc
)
target_include_directories(umx_ev_test PRIVATE ../src)
target_link_libraries(umx_ev_test PRIVATE umx_ev umx_pal GTest::gtest_main Threads::Threads)
add_test(NAME umx_ev_test COMMAND umx_ev_test)
