cmake_minimum_required(VERSION 3.16)
project(temsys_sim C)

add_library(temsys_sim STATIC
    src/sim_signal.c
    src/sim_plant.c
    src/sim_sensor.c
    src/sim_metrics.c
    src/sim_rls.c
    src/sim_runner.c
)
add_library(temsys::sim ALIAS temsys_sim)

target_include_directories(temsys_sim PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
set_target_properties(temsys_sim PROPERTIES C_STANDARD 99 C_STANDARD_REQUIRED ON)
target_link_libraries(temsys_sim PUBLIC temsys::core)

if(TEMSYS_ENABLE_DYNAMIC_ALLOC AND TARGET ctrl_pid AND TARGET ctrl_imc AND TARGET flt_lpf AND TARGET flt_ema AND TARGET flt_abg AND TARGET att_madgwick)
    add_library(temsys_studio SHARED src/sim_bridge.c)
    set_target_properties(temsys_studio PROPERTIES
        C_STANDARD 99
        C_STANDARD_REQUIRED ON
        WINDOWS_EXPORT_ALL_SYMBOLS ON
    )
    target_link_libraries(temsys_studio PRIVATE
        temsys::sim
        temsys::ctrl_pid
        temsys::ctrl_imc
        temsys::flt_lpf
        temsys::flt_ema
        temsys::flt_abg
        temsys::att_madgwick
    )
endif()

if(BUILD_TESTING AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/test/CMakeLists.txt")
    add_subdirectory(test)
endif()

option(TEMSYS_BUILD_BENCHMARKS "Build host latency benchmarks" OFF)
if(TEMSYS_BUILD_BENCHMARKS AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/bench/CMakeLists.txt")
    add_subdirectory(bench)
endif()
