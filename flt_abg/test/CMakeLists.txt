cmake_minimum_required(VERSION 3.16)
project(test_flt_abg C)

set(CMAKE_C_STANDARD 99)

add_executable(test_flt_abg
    test_flt_abg.c
)

if(TARGET flt_abg)
    target_link_libraries(test_flt_abg PRIVATE flt_abg)
else()
    target_sources(test_flt_abg PRIVATE ../src/flt_abg.c)
    target_include_directories(test_flt_abg PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/../include"
        "${CMAKE_CURRENT_SOURCE_DIR}/../../core/include"
    )
    target_link_libraries(test_flt_abg PRIVATE m)
endif()

enable_testing()
add_test(NAME test_flt_abg COMMAND test_flt_abg)
