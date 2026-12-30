if(DEFINED IDF_VER)
    idf_component_register(
        SRCS "src/att_mahony.c"
        INCLUDE_DIRS "include" "../core/include"
    )
else()
    cmake_minimum_required(VERSION 3.16)
    project(att_mahony C)

    add_library(att_mahony STATIC src/att_mahony.c)
    add_library(temsys::att_mahony ALIAS att_mahony)

    target_include_directories(att_mahony PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
    set_target_properties(att_mahony PROPERTIES C_STANDARD 99 C_STANDARD_REQUIRED ON)

    if(TARGET temsys_core)
        target_link_libraries(att_mahony PUBLIC temsys::core)
    else()
        target_include_directories(att_mahony PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/../core/include")
        if(NOT MSVC)
            target_link_libraries(att_mahony PUBLIC m)
        endif()
    endif()

    option(BUILD_TESTING "Build host unit tests" ON)
    if(BUILD_TESTING AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/test/CMakeLists.txt")
        enable_testing()
        add_subdirectory(test)
    endif()
endif()
