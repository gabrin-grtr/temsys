cmake_minimum_required(VERSION 3.16)
project(test_ctrl_onoff_host C)
set(CMAKE_C_STANDARD 99)

add_executable(test_ctrl_onoff_host test_ctrl_onoff_host.c)
target_link_libraries(test_ctrl_onoff_host PRIVATE ctrl_onoff)

enable_testing()
add_test(NAME test_ctrl_onoff_host COMMAND test_ctrl_onoff_host)
