cmake_minimum_required(VERSION 3.16)
project(test_obs_ekf C)

set(CMAKE_C_STANDARD 99)

add_executable(test_obs_ekf
    test_obs_ekf.c
)

if(TARGET obs_ekf)
    target_link_libraries(test_obs_ekf PRIVATE obs_ekf)
else()
    target_sources(test_obs_ekf PRIVATE ../src/obs_ekf.c)
    target_include_directories(test_obs_ekf PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/../include"
        "${CMAKE_CURRENT_SOURCE_DIR}/../../core/include"
    )
    target_link_libraries(test_obs_ekf PRIVATE m)
endif()

enable_testing()
add_test(NAME test_obs_ekf COMMAND test_obs_ekf)
