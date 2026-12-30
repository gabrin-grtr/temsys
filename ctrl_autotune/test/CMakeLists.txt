cmake_minimum_required(VERSION 3.16)
project(test_ctrl_autotune C)

set(CMAKE_C_STANDARD 99)

add_executable(test_ctrl_autotune
    test_ctrl_autotune.c
)

if(TARGET ctrl_autotune)
    target_link_libraries(test_ctrl_autotune PRIVATE ctrl_autotune)
else()
    target_sources(test_ctrl_autotune PRIVATE ../src/ctrl_autotune.c)
    target_include_directories(test_ctrl_autotune PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/../include"
        "${CMAKE_CURRENT_SOURCE_DIR}/../../core/include"
    )
    target_link_libraries(test_ctrl_autotune PRIVATE m)
endif()

enable_testing()
add_test(NAME test_ctrl_autotune COMMAND test_ctrl_autotune)
