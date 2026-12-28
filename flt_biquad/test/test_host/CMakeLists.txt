cmake_minimum_required(VERSION 3.16)
project(test_flt_biquad_host C)
set(CMAKE_C_STANDARD 99)

add_executable(test_flt_biquad_host test_flt_biquad_host.c)
target_link_libraries(test_flt_biquad_host PRIVATE flt_biquad)

enable_testing()
add_test(NAME test_flt_biquad_host COMMAND test_flt_biquad_host)
