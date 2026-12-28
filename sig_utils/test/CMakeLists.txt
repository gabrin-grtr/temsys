cmake_minimum_required(VERSION 3.16)
project(test_sig_utils C)

set(CMAKE_C_STANDARD 99)

add_executable(test_sig_utils
    test_sig_utils.c
)

if(TARGET sig_utils)
    target_link_libraries(test_sig_utils PRIVATE sig_utils)
else()
    target_sources(test_sig_utils PRIVATE ../src/sig_utils.c)
    target_include_directories(test_sig_utils PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/../include"
        "${CMAKE_CURRENT_SOURCE_DIR}/../../core/include"
    )
    target_link_libraries(test_sig_utils PRIVATE m)
endif()

enable_testing()
add_test(NAME test_sig_utils COMMAND test_sig_utils)
