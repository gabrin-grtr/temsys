cmake_minimum_required(VERSION 3.16)
project(temsys_core C)

add_library(temsys_core INTERFACE)
add_library(temsys::core ALIAS temsys_core)

target_include_directories(temsys_core INTERFACE
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
)

if(TEMSYS_ENABLE_DYNAMIC_ALLOC)
    target_compile_definitions(temsys_core INTERFACE TEMSYS_ENABLE_DYNAMIC_ALLOC=1)
else()
    target_compile_definitions(temsys_core INTERFACE TEMSYS_ENABLE_DYNAMIC_ALLOC=0)
endif()

if(TEMSYS_USE_DOUBLE)
    target_compile_definitions(temsys_core INTERFACE TEMSYS_USE_DOUBLE=1)
else()
    target_compile_definitions(temsys_core INTERFACE TEMSYS_USE_DOUBLE=0)
endif()

if(DEFINED TEMSYS_ENABLE_SAFETY_CHECKS AND NOT TEMSYS_ENABLE_SAFETY_CHECKS)
    target_compile_definitions(temsys_core INTERFACE TEMSYS_ENABLE_SAFETY_CHECKS=0)
else()
    target_compile_definitions(temsys_core INTERFACE TEMSYS_ENABLE_SAFETY_CHECKS=1)
endif()

if(DEFINED TEMSYS_ENABLE_DIAGNOSTICS AND NOT TEMSYS_ENABLE_DIAGNOSTICS)
    target_compile_definitions(temsys_core INTERFACE TEMSYS_ENABLE_DIAGNOSTICS=0)
else()
    target_compile_definitions(temsys_core INTERFACE TEMSYS_ENABLE_DIAGNOSTICS=1)
endif()

if(NOT MSVC)
    target_link_libraries(temsys_core INTERFACE m)
endif()
