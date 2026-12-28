# Testing

## Test Levels

* **Host unit tests:** `<module>/test/test_host/test_<module>_host.c`, executed via CTest.
* **SIL integration tests:** `sim/test/test_sim_host.c`, combining controllers, filters, observers, plants, and fault injection.
* **ESP-IDF Unity adapters:** `<module>/test/test_mcu/`, guarded by `if(DEFINED IDF_VER)`.

## Running Host Tests

```bash
ctest --test-dir build --output-on-failure
```

Run a single test target by name:

```bash
ctest --test-dir build -R test_<module>_host --output-on-failure
```

## Verification Matrix

`.github/workflows/ci.yml` runs these configurations:

1. Static float build with `TEMSYS_BUILD_SIM=ON`, strict warnings (including `-Wdouble-promotion` and `-Wstrict-prototypes`), and sanitizers enabled.
2. Dynamic double build with `TEMSYS_BUILD_SIM=ON`, strict warnings, and sanitizers enabled.
3. Stripped build with `TEMSYS_ENABLE_SAFETY_CHECKS=OFF`, `TEMSYS_ENABLE_DIAGNOSTICS=OFF`, and `TEMSYS_ENABLE_LTO=ON`, plus an automated `nm -u` symbol check verifying zero heap allocation references (`malloc`, `calloc`, `realloc`, `free`) in static module archives.
4. Static analysis with `cppcheck` (`warning`, `performance`, and `portability` checks under C99).
5. Doxygen generation (`doxygen Doxyfile`).
