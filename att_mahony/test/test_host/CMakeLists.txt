cmake_minimum_required(VERSION 3.16)
project(test_att_mahony_host C)
set(CMAKE_C_STANDARD 99)

add_executable(test_att_mahony_host test_att_mahony_host.c)
target_link_libraries(test_att_mahony_host PRIVATE att_mahony)

enable_testing()
add_test(NAME test_att_mahony_host COMMAND test_att_mahony_host)
