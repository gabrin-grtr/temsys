if(DEFINED IDF_VER)
    idf_component_register(
        SRCS "src/flt_complementary.c"
        INCLUDE_DIRS "include" "../core/include"
    )
else()
    cmake_minimum_required(VERSION 3.16)
    project(flt_complementary C)

    add_library(flt_complementary STATIC src/flt_complementary.c)
    add_library(temsys::flt_complementary ALIAS flt_complementary)

    target_include_directories(flt_complementary PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
    set_target_properties(flt_complementary PROPERTIES C_STANDARD 99 C_STANDARD_REQUIRED ON)

    if(TARGET temsys_core)
        target_link_libraries(flt_complementary PUBLIC temsys::core)
    else()
        target_include_directories(flt_complementary PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/../core/include")
        if(NOT MSVC)
            target_link_libraries(flt_complementary PUBLIC m)
        endif()
    endif()

    option(BUILD_TESTING "Build host unit tests" ON)
    if(BUILD_TESTING AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/test/CMakeLists.txt")
        enable_testing()
        add_subdirectory(test)
    endif()
endif()
