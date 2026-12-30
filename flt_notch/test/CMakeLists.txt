cmake_minimum_required(VERSION 3.16)
project(test_flt_notch C)

set(CMAKE_C_STANDARD 99)

add_executable(test_flt_notch
    test_flt_notch.c
)

if(TARGET flt_notch)
    target_link_libraries(test_flt_notch PRIVATE flt_notch)
else()
    target_sources(test_flt_notch PRIVATE ../src/flt_notch.c)
    target_include_directories(test_flt_notch PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/../include"
        "${CMAKE_CURRENT_SOURCE_DIR}/../../core/include"
    )
    target_link_libraries(test_flt_notch PRIVATE m)
endif()

enable_testing()
add_test(NAME test_flt_notch COMMAND test_flt_notch)
