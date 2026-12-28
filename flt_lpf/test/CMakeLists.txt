cmake_minimum_required(VERSION 3.16)
project(test_flt_lpf C)

set(CMAKE_C_STANDARD 99)

add_executable(test_flt_lpf
    test_flt_lpf.c
)

if(TARGET flt_lpf)
    target_link_libraries(test_flt_lpf PRIVATE flt_lpf)
else()
    target_sources(test_flt_lpf PRIVATE ../src/flt_lpf.c)
    target_include_directories(test_flt_lpf PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/../include"
        "${CMAKE_CURRENT_SOURCE_DIR}/../../core/include"
    )
    target_link_libraries(test_flt_lpf PRIVATE m)
endif()

enable_testing()
add_test(NAME test_flt_lpf COMMAND test_flt_lpf)
