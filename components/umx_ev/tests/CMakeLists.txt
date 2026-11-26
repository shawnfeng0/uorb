cmake_minimum_required(VERSION 3.10)

# GTest is fetched by the parent project, no need to find_package
find_package(Threads REQUIRED)

add_executable(umx_ev_test umx_ev_test.cc)
target_link_libraries(umx_ev_test PRIVATE umx_ev GTest::gtest_main Threads::Threads)
add_test(umx_ev_test umx_ev_test)
