cmake_minimum_required(VERSION 3.16)
project(test_flt_ema C)

set(CMAKE_C_STANDARD 99)

add_executable(test_flt_ema
    test_flt_ema.c
)

if(TARGET flt_ema)
    target_link_libraries(test_flt_ema PRIVATE flt_ema)
else()
    target_sources(test_flt_ema PRIVATE ../src/flt_ema.c)
    target_include_directories(test_flt_ema PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/../include"
        "${CMAKE_CURRENT_SOURCE_DIR}/../../core/include"
    )
    target_link_libraries(test_flt_ema PRIVATE m)
endif()

enable_testing()
add_test(NAME test_flt_ema COMMAND test_flt_ema)
