cmake_minimum_required(VERSION 3.16)
project(test_ctrl_leadlag C)

set(CMAKE_C_STANDARD 99)

add_executable(test_ctrl_leadlag
    test_ctrl_leadlag.c
)

if(TARGET ctrl_leadlag)
    target_link_libraries(test_ctrl_leadlag PRIVATE ctrl_leadlag)
else()
    target_sources(test_ctrl_leadlag PRIVATE ../src/ctrl_leadlag.c)
    target_include_directories(test_ctrl_leadlag PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/../include"
        "${CMAKE_CURRENT_SOURCE_DIR}/../../core/include"
    )
    target_link_libraries(test_ctrl_leadlag PRIVATE m)
endif()

enable_testing()
add_test(NAME test_ctrl_leadlag COMMAND test_ctrl_leadlag)
