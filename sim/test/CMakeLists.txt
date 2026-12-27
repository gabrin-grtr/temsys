cmake_minimum_required(VERSION 3.16)
project(test_sim_host C)

set(CMAKE_C_STANDARD 99)

add_executable(test_sim_host
    test_sim_host.c
)

target_link_libraries(test_sim_host PRIVATE
    temsys::sim
    temsys::ctrl_pid
    temsys::ctrl_imc
    temsys::filter_lpf
)

enable_testing()
add_test(NAME test_sim_host COMMAND test_sim_host)
