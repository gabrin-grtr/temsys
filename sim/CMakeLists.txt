cmake_minimum_required(VERSION 3.16)
project(csc_sim C)

add_library(csc_sim STATIC
    src/sim_signal.c
    src/sim_plant.c
    src/sim_sensor.c
    src/sim_metrics.c
)
add_library(csc::sim ALIAS csc_sim)

target_include_directories(csc_sim PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
set_target_properties(csc_sim PROPERTIES C_STANDARD 99 C_STANDARD_REQUIRED ON)
target_link_libraries(csc_sim PUBLIC csc::core)

if(BUILD_TESTING AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/test/CMakeLists.txt")
    add_subdirectory(test)
endif()
