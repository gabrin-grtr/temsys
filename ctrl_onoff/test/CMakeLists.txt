cmake_minimum_required(VERSION 3.16)
project(test_ctrl_onoff C)

set(CMAKE_C_STANDARD 99)

add_executable(test_ctrl_onoff
    test_ctrl_onoff.c
)

if(TARGET ctrl_onoff)
    target_link_libraries(test_ctrl_onoff PRIVATE ctrl_onoff)
else()
    target_sources(test_ctrl_onoff PRIVATE ../src/ctrl_onoff.c)
    target_include_directories(test_ctrl_onoff PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/../include"
        "${CMAKE_CURRENT_SOURCE_DIR}/../../core/include"
    )
    target_link_libraries(test_ctrl_onoff PRIVATE m)
endif()

enable_testing()
add_test(NAME test_ctrl_onoff COMMAND test_ctrl_onoff)
