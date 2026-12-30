if(DEFINED IDF_VER)
    idf_component_register(
        SRCS "src/obs_kalman.c"
        INCLUDE_DIRS "include" "../core/include"
    )
else()
    cmake_minimum_required(VERSION 3.16)
    project(obs_kalman C)

    add_library(obs_kalman STATIC src/obs_kalman.c)
    add_library(temsys::obs_kalman ALIAS obs_kalman)

    target_include_directories(obs_kalman PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
    set_target_properties(obs_kalman PROPERTIES C_STANDARD 99 C_STANDARD_REQUIRED ON)

    if(TARGET temsys_core)
        target_link_libraries(obs_kalman PUBLIC temsys::core)
    else()
        target_include_directories(obs_kalman PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/../core/include")
        if(NOT MSVC)
            target_link_libraries(obs_kalman PUBLIC m)
        endif()
    endif()

    option(BUILD_TESTING "Build host unit tests" ON)
    if(BUILD_TESTING AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/test/CMakeLists.txt")
        enable_testing()
        add_subdirectory(test)
    endif()
endif()
