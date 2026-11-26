project(umx_example_tcp_topic_listener)

add_executable(${PROJECT_NAME} tcp_topic_listener_test.cc)
target_include_directories(${PROJECT_NAME} PRIVATE ${CMAKE_SOURCE_DIR}/tools/umx_tcp_topic_listener_lib/include)
target_link_libraries(${PROJECT_NAME} PRIVATE umx_examples_msgs umx_tcp_topic_listener_lib umx)
