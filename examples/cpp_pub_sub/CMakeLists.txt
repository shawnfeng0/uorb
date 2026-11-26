project(umx_example_cpp_pub_sub)

add_executable(${PROJECT_NAME} cpp_pub_sub.cc)
target_link_libraries(${PROJECT_NAME} PRIVATE umx_examples_msgs umx)

# pthread
find_package(Threads REQUIRED)
target_link_libraries(${PROJECT_NAME} PRIVATE Threads::Threads)

add_executable(cpp_pub_sub_event_loop cpp_pub_sub_event_loop.cc)
target_link_libraries(cpp_pub_sub_event_loop PRIVATE umx_examples_msgs umx Threads::Threads)

add_executable(cpp_pub_sub_multi cpp_pub_sub_multi.cc)
target_link_libraries(cpp_pub_sub_multi PRIVATE umx_examples_msgs umx Threads::Threads)

add_executable(cpp_subscription_interval cpp_subscription_interval.cc)
target_link_libraries(cpp_subscription_interval PRIVATE umx_examples_msgs umx Threads::Threads)
