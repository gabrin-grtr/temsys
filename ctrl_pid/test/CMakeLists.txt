cmake_minimum_required(VERSION 3.16)
project(test_ctrl_pid C)

set(CMAKE_C_STANDARD 99)

add_executable(test_ctrl_pid
    test_ctrl_pid.c
)

if(TARGET ctrl_pid)
    target_link_libraries(test_ctrl_pid PRIVATE ctrl_pid)
else()
    target_sources(test_ctrl_pid PRIVATE ../src/ctrl_pid.c)
    target_include_directories(test_ctrl_pid PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/../include"
        "${CMAKE_CURRENT_SOURCE_DIR}/../../core/include"
    )
    target_link_libraries(test_ctrl_pid PRIVATE m)
endif()

enable_testing()
add_test(NAME test_ctrl_pid COMMAND test_ctrl_pid)
