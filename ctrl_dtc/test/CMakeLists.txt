cmake_minimum_required(VERSION 3.16)
project(test_ctrl_dtc C)

set(CMAKE_C_STANDARD 99)

add_executable(test_ctrl_dtc
    test_ctrl_dtc.c
)

if(TARGET ctrl_dtc)
    target_link_libraries(test_ctrl_dtc PRIVATE ctrl_dtc)
else()
    target_sources(test_ctrl_dtc PRIVATE ../src/ctrl_dtc.c)
    target_include_directories(test_ctrl_dtc PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/../include"
        "${CMAKE_CURRENT_SOURCE_DIR}/../../core/include"
    )
    target_link_libraries(test_ctrl_dtc PRIVATE m)
endif()

enable_testing()
add_test(NAME test_ctrl_dtc COMMAND test_ctrl_dtc)
