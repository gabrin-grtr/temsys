cmake_minimum_required(VERSION 3.16)
project(test_sig_spectral_host C)
set(CMAKE_C_STANDARD 99)

add_executable(test_sig_spectral_host test_sig_spectral_host.c)
target_link_libraries(test_sig_spectral_host PRIVATE sig_spectral)

enable_testing()
add_test(NAME test_sig_spectral_host COMMAND test_sig_spectral_host)
