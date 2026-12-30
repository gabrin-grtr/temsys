if(DEFINED IDF_VER)
    idf_component_register(
        SRCS "src/ctrl_dtc.c"
        INCLUDE_DIRS "include" "../core/include"
    )
else()
    cmake_minimum_required(VERSION 3.16)
    project(ctrl_dtc C)

    add_library(ctrl_dtc STATIC src/ctrl_dtc.c)
    add_library(temsys::ctrl_dtc ALIAS ctrl_dtc)

    target_include_directories(ctrl_dtc PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
    set_target_properties(ctrl_dtc PROPERTIES C_STANDARD 99 C_STANDARD_REQUIRED ON)

    if(TARGET temsys_core)
        target_link_libraries(ctrl_dtc PUBLIC temsys::core)
    else()
        target_include_directories(ctrl_dtc PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/../core/include")
        if(NOT MSVC)
            target_link_libraries(ctrl_dtc PUBLIC m)
        endif()
    endif()

    option(BUILD_TESTING "Build host unit tests" ON)
    if(BUILD_TESTING AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/test/CMakeLists.txt")
        enable_testing()
        add_subdirectory(test)
    endif()
endif()
