cmake_minimum_required(VERSION 3.16)
project(test_obs_ekf_host C)

set(CMAKE_C_STANDARD 99)

add_executable(test_obs_ekf_host test_obs_ekf_host.c)
target_link_libraries(test_obs_ekf_host PRIVATE temsys::obs_ekf)

enable_testing()
add_test(NAME test_obs_ekf_host COMMAND test_obs_ekf_host)
