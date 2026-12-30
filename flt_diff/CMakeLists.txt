if(DEFINED IDF_VER)
    idf_component_register(
        SRCS "src/flt_diff.c"
        INCLUDE_DIRS "include" "../core/include"
    )
else()
    cmake_minimum_required(VERSION 3.16)
    project(flt_diff C)

    add_library(flt_diff STATIC src/flt_diff.c)
    add_library(temsys::flt_diff ALIAS flt_diff)

    target_include_directories(flt_diff PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
    set_target_properties(flt_diff PROPERTIES C_STANDARD 99 C_STANDARD_REQUIRED ON)

    if(TARGET temsys_core)
        target_link_libraries(flt_diff PUBLIC temsys::core)
    else()
        target_include_directories(flt_diff PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/../core/include")
        if(NOT MSVC)
            target_link_libraries(flt_diff PUBLIC m)
        endif()
    endif()

    option(BUILD_TESTING "Build host unit tests" ON)
    if(BUILD_TESTING AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/test/CMakeLists.txt")
        enable_testing()
        add_subdirectory(test)
    endif()
endif()
