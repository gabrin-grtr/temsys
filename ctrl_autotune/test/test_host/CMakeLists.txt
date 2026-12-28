cmake_minimum_required(VERSION 3.16)
project(test_ctrl_autotune_host C)

set(CMAKE_C_STANDARD 99)

add_executable(test_ctrl_autotune_host test_ctrl_autotune_host.c)
target_link_libraries(test_ctrl_autotune_host PRIVATE temsys::ctrl_autotune)

enable_testing()
add_test(NAME test_ctrl_autotune_host COMMAND test_ctrl_autotune_host)
