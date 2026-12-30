cmake_minimum_required(VERSION 3.16)
project(test_flt_complementary C)

set(CMAKE_C_STANDARD 99)

add_executable(test_flt_complementary
    test_flt_complementary.c
)

if(TARGET flt_complementary)
    target_link_libraries(test_flt_complementary PRIVATE flt_complementary)
else()
    target_sources(test_flt_complementary PRIVATE ../src/flt_complementary.c)
    target_include_directories(test_flt_complementary PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/../include"
        "${CMAKE_CURRENT_SOURCE_DIR}/../../core/include"
    )
    target_link_libraries(test_flt_complementary PRIVATE m)
endif()

enable_testing()
add_test(NAME test_flt_complementary COMMAND test_flt_complementary)
