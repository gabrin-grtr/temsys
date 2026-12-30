if(DEFINED IDF_VER)
    idf_component_register(
        SRCS "src/flt_notch.c"
        INCLUDE_DIRS "include" "../core/include"
    )
else()
    cmake_minimum_required(VERSION 3.16)
    project(flt_notch C)

    add_library(flt_notch STATIC src/flt_notch.c)
    add_library(temsys::flt_notch ALIAS flt_notch)

    target_include_directories(flt_notch PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
    set_target_properties(flt_notch PROPERTIES C_STANDARD 99 C_STANDARD_REQUIRED ON)

    if(TARGET temsys_core)
        target_link_libraries(flt_notch PUBLIC temsys::core)
    else()
        target_include_directories(flt_notch PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/../core/include")
        if(NOT MSVC)
            target_link_libraries(flt_notch PUBLIC m)
        endif()
    endif()

    option(BUILD_TESTING "Build host unit tests" ON)
    if(BUILD_TESTING AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/test/CMakeLists.txt")
        enable_testing()
        add_subdirectory(test)
    endif()
endif()
