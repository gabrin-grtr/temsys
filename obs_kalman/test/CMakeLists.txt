cmake_minimum_required(VERSION 3.16)
project(test_obs_kalman C)

set(CMAKE_C_STANDARD 99)

add_executable(test_obs_kalman
    test_obs_kalman.c
)

if(TARGET obs_kalman)
    target_link_libraries(test_obs_kalman PRIVATE obs_kalman)
else()
    target_sources(test_obs_kalman PRIVATE ../src/obs_kalman.c)
    target_include_directories(test_obs_kalman PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/../include"
        "${CMAKE_CURRENT_SOURCE_DIR}/../../core/include"
    )
    target_link_libraries(test_obs_kalman PRIVATE m)
endif()

enable_testing()
add_test(NAME test_obs_kalman COMMAND test_obs_kalman)
