cmake_minimum_required(VERSION 3.16)
project(test_flt_biquad C)

set(CMAKE_C_STANDARD 99)

add_executable(test_flt_biquad
    test_flt_biquad.c
)

if(TARGET flt_biquad)
    target_link_libraries(test_flt_biquad PRIVATE flt_biquad)
else()
    target_sources(test_flt_biquad PRIVATE ../src/flt_biquad.c)
    target_include_directories(test_flt_biquad PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/../include"
        "${CMAKE_CURRENT_SOURCE_DIR}/../../core/include"
    )
    target_link_libraries(test_flt_biquad PRIVATE m)
endif()

enable_testing()
add_test(NAME test_flt_biquad COMMAND test_flt_biquad)
