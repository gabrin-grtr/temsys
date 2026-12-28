cmake_minimum_required(VERSION 3.16)
project(test_flt_median C)

set(CMAKE_C_STANDARD 99)

add_executable(test_flt_median
    test_flt_median.c
)

if(TARGET flt_median)
    target_link_libraries(test_flt_median PRIVATE flt_median)
else()
    target_sources(test_flt_median PRIVATE ../src/flt_median.c)
    target_include_directories(test_flt_median PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/../include"
        "${CMAKE_CURRENT_SOURCE_DIR}/../../core/include"
    )
    target_link_libraries(test_flt_median PRIVATE m)
endif()

enable_testing()
add_test(NAME test_flt_median COMMAND test_flt_median)
