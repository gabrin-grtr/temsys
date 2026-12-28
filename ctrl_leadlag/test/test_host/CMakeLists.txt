cmake_minimum_required(VERSION 3.16)
project(test_ctrl_leadlag_host C)
set(CMAKE_C_STANDARD 99)

add_executable(test_ctrl_leadlag_host test_ctrl_leadlag_host.c)
target_link_libraries(test_ctrl_leadlag_host PRIVATE ctrl_leadlag)

enable_testing()
add_test(NAME test_ctrl_leadlag_host COMMAND test_ctrl_leadlag_host)
