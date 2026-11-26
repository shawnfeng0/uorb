project(umx_examples_msgs LANGUAGES NONE)

find_package(Python3 COMPONENTS Interpreter Development)
# We have a custom error message to tell users how to install python3.
if (NOT Python3_Interpreter_FOUND)
    message(FATAL_ERROR "Python 3 not found. Please install Python 3:\n"
            "    Ubuntu: sudo apt install python3 python3-dev python3-pip\n"
            "    macOS: brew install python")
endif ()

file(GLOB msg_files
        *.msg
        )

set(msg_out_path ${CMAKE_CURRENT_BINARY_DIR}/umx/topics)
set(msg_source_out_path ${CMAKE_CURRENT_BINARY_DIR}/umx/topics_sources)

set(umx_headers)
set(umx_sources ${msg_source_out_path}/umx_topics.cc)
foreach (msg_file ${msg_files})
    get_filename_component(msg ${msg_file} NAME_WE)
    list(APPEND umx_headers ${msg_out_path}/${msg}.h)
    list(APPEND umx_sources ${msg_source_out_path}/${msg}.cc)
endforeach ()

set(tools_root ${CMAKE_CURRENT_SOURCE_DIR}/../../tools/msg)

# Generate UMX headers
add_custom_command(OUTPUT ${umx_headers}
        COMMAND ${Python3_EXECUTABLE} ${tools_root}/tools/generate_umx_topic_files.py
        --headers
        -f ${msg_files}
        -i ${CMAKE_CURRENT_SOURCE_DIR}
        -o ${msg_out_path}
        -e ${tools_root}/templates/umx
        -t ${CMAKE_CURRENT_BINARY_DIR}/tmp/headers
        -q
        DEPENDS
        ${msg_files}
        ${tools_root}/templates/umx/msg.h.em
        ${tools_root}/templates/umx/umx_topics.h.em
        ${tools_root}/tools/generate_umx_topic_files.py
        COMMENT "Generating UMX topic headers"
        WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
        VERBATIM
        )

# Generate UMX sources
add_custom_command(OUTPUT ${umx_sources}
        COMMAND ${Python3_EXECUTABLE} ${tools_root}/tools/generate_umx_topic_files.py
        --sources
        -f ${msg_files}
        -i ${CMAKE_CURRENT_SOURCE_DIR}
        -o ${msg_source_out_path}
        -e ${tools_root}/templates/umx
        -t ${CMAKE_CURRENT_BINARY_DIR}/tmp/sources
        -q
        ${added_arguments}
        DEPENDS
        ${msg_files}
        ${tools_root}/templates/umx/msg.cc.em
        ${tools_root}/templates/umx/umx_topics.cc.em
        ${tools_root}/tools/generate_umx_topic_files.py
        COMMENT "Generating UMX topic sources"
        WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
        VERBATIM
        )

add_library(${PROJECT_NAME} ${umx_sources} ${umx_headers})
target_include_directories(${PROJECT_NAME} PUBLIC ${CMAKE_CURRENT_BINARY_DIR})
target_link_libraries(${PROJECT_NAME} PUBLIC umx)
