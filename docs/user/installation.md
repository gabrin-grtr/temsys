# Installation

Integrate Temsys into your project through CMake, ESP-IDF, or direct source compilation.

## CMake

Add the repository as a subdirectory and link either individual module targets or the aggregate target `temsys::all`:

```cmake
add_subdirectory(external/temsys)
target_link_libraries(my_app PRIVATE temsys::ctrl_pid temsys::flt_lpf)
```

To include every enabled module:

```cmake
target_link_libraries(my_app PRIVATE temsys::all)
```

## ESP-IDF

Register the repository directory in your root `CMakeLists.txt`:

```cmake
list(APPEND EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/external/temsys")
```

List the required module directories in the `REQUIRES` clause of your component:

```cmake
idf_component_register(
    SRCS "main.c"
    REQUIRES core flt_lpf ctrl_pid
)
```

## Direct Source Integration

Add `core/include/` plus the `include/` and `src/` directories of each selected module to your compiler invocation. Link the standard math library (`-lm`) on platforms that require it.
