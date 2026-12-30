cmake_minimum_required(VERSION 3.16)
project(test_att_madgwick C)

set(CMAKE_C_STANDARD 99)

add_executable(test_att_madgwick
    test_att_madgwick.c
)

if(TARGET att_madgwick)
    target_link_libraries(test_att_madgwick PRIVATE att_madgwick)
else()
    target_sources(test_att_madgwick PRIVATE ../src/att_madgwick.c)
    target_include_directories(test_att_madgwick PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/../include"
        "${CMAKE_CURRENT_SOURCE_DIR}/../../core/include"
    )
    target_link_libraries(test_att_madgwick PRIVATE m)
endif()

enable_testing()
add_test(NAME test_att_madgwick COMMAND test_att_madgwick)
