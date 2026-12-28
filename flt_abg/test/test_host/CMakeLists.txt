cmake_minimum_required(VERSION 3.16)
project(test_flt_abg_host C)

set(CMAKE_C_STANDARD 99)

add_executable(test_flt_abg_host
    test_flt_abg_host.c
)

if(TARGET flt_abg)
    target_link_libraries(test_flt_abg_host PRIVATE flt_abg)
else()
    target_sources(test_flt_abg_host PRIVATE ../../src/flt_abg.c)
    target_include_directories(test_flt_abg_host PRIVATE
        ../../include
        ../../../core/include
    )
    target_link_libraries(test_flt_abg_host PRIVATE m)
endif()

enable_testing()
add_test(NAME test_flt_abg_host COMMAND test_flt_abg_host)
