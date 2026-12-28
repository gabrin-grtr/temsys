cmake_minimum_required(VERSION 3.16)
project(test_sig_spectral C)

set(CMAKE_C_STANDARD 99)

add_executable(test_sig_spectral
    test_sig_spectral.c
)

if(TARGET sig_spectral)
    target_link_libraries(test_sig_spectral PRIVATE sig_spectral)
else()
    target_sources(test_sig_spectral PRIVATE ../src/sig_spectral.c)
    target_include_directories(test_sig_spectral PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/../include"
        "${CMAKE_CURRENT_SOURCE_DIR}/../../core/include"
    )
    target_link_libraries(test_sig_spectral PRIVATE m)
endif()

enable_testing()
add_test(NAME test_sig_spectral COMMAND test_sig_spectral)
