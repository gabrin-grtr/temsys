if(DEFINED IDF_VER)
    idf_component_register(
        SRCS "src/sig_utils.c"
        INCLUDE_DIRS "include" "../core/include"
    )
else()
    cmake_minimum_required(VERSION 3.16)
    project(sig_utils C)

    add_library(sig_utils STATIC src/sig_utils.c)
    add_library(temsys::sig_utils ALIAS sig_utils)

    target_include_directories(sig_utils PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
    set_target_properties(sig_utils PROPERTIES C_STANDARD 99 C_STANDARD_REQUIRED ON)

    if(TARGET temsys_core)
        target_link_libraries(sig_utils PUBLIC temsys::core)
    else()
        target_include_directories(sig_utils PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/../core/include")
        if(NOT MSVC)
            target_link_libraries(sig_utils PUBLIC m)
        endif()
    endif()

    option(BUILD_TESTING "Build host unit tests" ON)
    if(BUILD_TESTING AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/test/CMakeLists.txt")
        enable_testing()
        add_subdirectory(test)
    endif()
endif()
