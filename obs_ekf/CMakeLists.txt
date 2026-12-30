if(DEFINED IDF_VER)
    idf_component_register(
        SRCS "src/obs_ekf.c"
        INCLUDE_DIRS "include" "../core/include"
    )
else()
    cmake_minimum_required(VERSION 3.16)
    project(obs_ekf C)

    add_library(obs_ekf STATIC src/obs_ekf.c)
    add_library(temsys::obs_ekf ALIAS obs_ekf)

    target_include_directories(obs_ekf PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
    set_target_properties(obs_ekf PROPERTIES C_STANDARD 99 C_STANDARD_REQUIRED ON)

    if(TARGET temsys_core)
        target_link_libraries(obs_ekf PUBLIC temsys::core)
    else()
        target_include_directories(obs_ekf PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/../core/include")
        if(NOT MSVC)
            target_link_libraries(obs_ekf PUBLIC m)
        endif()
    endif()

    option(BUILD_TESTING "Build host unit tests" ON)
    if(BUILD_TESTING AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/test/CMakeLists.txt")
        enable_testing()
        add_subdirectory(test)
    endif()
endif()
