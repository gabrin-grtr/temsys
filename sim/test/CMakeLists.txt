cmake_minimum_required(VERSION 3.16)
project(test_sim C)

set(CMAKE_C_STANDARD 99)

add_executable(test_sim
    test_sim.c
)

target_link_libraries(test_sim PRIVATE
    temsys::sim
    temsys::all
)

enable_testing()
add_test(NAME test_sim COMMAND test_sim)
