cmake_minimum_required(VERSION 3.16)
project(test_att_mahony C)

set(CMAKE_C_STANDARD 99)

add_executable(test_att_mahony
    test_att_mahony.c
)

if(TARGET att_mahony)
    target_link_libraries(test_att_mahony PRIVATE att_mahony)
else()
    target_sources(test_att_mahony PRIVATE ../src/att_mahony.c)
    target_include_directories(test_att_mahony PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/../include"
        "${CMAKE_CURRENT_SOURCE_DIR}/../../core/include"
    )
    target_link_libraries(test_att_mahony PRIVATE m)
endif()

enable_testing()
add_test(NAME test_att_mahony COMMAND test_att_mahony)
