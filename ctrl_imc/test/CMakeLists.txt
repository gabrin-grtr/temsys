cmake_minimum_required(VERSION 3.16)
project(test_ctrl_imc C)

set(CMAKE_C_STANDARD 99)

add_executable(test_ctrl_imc
    test_ctrl_imc.c
)

if(TARGET ctrl_imc)
    target_link_libraries(test_ctrl_imc PRIVATE ctrl_imc)
else()
    target_sources(test_ctrl_imc PRIVATE ../src/ctrl_imc.c)
    target_include_directories(test_ctrl_imc PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/../include"
        "${CMAKE_CURRENT_SOURCE_DIR}/../../core/include"
    )
    target_link_libraries(test_ctrl_imc PRIVATE m)
endif()

enable_testing()
add_test(NAME test_ctrl_imc COMMAND test_ctrl_imc)
