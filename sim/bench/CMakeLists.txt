cmake_minimum_required(VERSION 3.16)
project(temsys_bench C)

set(CMAKE_C_STANDARD 99)

add_executable(bench_host
    bench_host.c
)

target_link_libraries(bench_host PRIVATE
    temsys::all
)
