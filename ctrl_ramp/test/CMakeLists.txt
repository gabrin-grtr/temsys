cmake_minimum_required(VERSION 3.16)
project(test_ctrl_ramp C)

set(CMAKE_C_STANDARD 99)

add_executable(test_ctrl_ramp
    test_ctrl_ramp.c
)

if(TARGET ctrl_ramp)
    target_link_libraries(test_ctrl_ramp PRIVATE ctrl_ramp)
else()
    target_sources(test_ctrl_ramp PRIVATE ../src/ctrl_ramp.c)
    target_include_directories(test_ctrl_ramp PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/../include"
        "${CMAKE_CURRENT_SOURCE_DIR}/../../core/include"
    )
    target_link_libraries(test_ctrl_ramp PRIVATE m)
endif()

enable_testing()
add_test(NAME test_ctrl_ramp COMMAND test_ctrl_ramp)
