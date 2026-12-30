if(DEFINED IDF_VER)
    idf_component_register(
        SRCS "src/ctrl_onoff.c"
        INCLUDE_DIRS "include" "../core/include"
    )
else()
    cmake_minimum_required(VERSION 3.16)
    project(ctrl_onoff C)

    add_library(ctrl_onoff STATIC src/ctrl_onoff.c)
    add_library(temsys::ctrl_onoff ALIAS ctrl_onoff)

    target_include_directories(ctrl_onoff PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
    set_target_properties(ctrl_onoff PROPERTIES C_STANDARD 99 C_STANDARD_REQUIRED ON)

    if(TARGET temsys_core)
        target_link_libraries(ctrl_onoff PUBLIC temsys::core)
    else()
        target_include_directories(ctrl_onoff PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/../core/include")
        if(NOT MSVC)
            target_link_libraries(ctrl_onoff PUBLIC m)
        endif()
    endif()

    option(BUILD_TESTING "Build host unit tests" ON)
    if(BUILD_TESTING AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/test/CMakeLists.txt")
        enable_testing()
        add_subdirectory(test)
    endif()
endif()
