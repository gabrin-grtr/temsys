# Testing

## Test Levels

* **Host unit tests:** located in `<module>/test/test_host/test_<module>_host.c` and executed via CTest. These are the primary, environment-agnostic test suites.
* **SIL integration tests:** located in `sim/test/test_sim_host.c`, combining controllers, filters, observers, plants, and fault injection.
* **Optional ESP-IDF Unity adapters:** located in `<module>/test/test_mcu/` and guarded by `if(DEFINED IDF_VER)`. They are not required for standard CMake builds.

## Running Host Tests

```bash
ctest --test-dir build --output-on-failure
```

Run a single test target by name:

```bash
ctest --test-dir build -R test_<module>_host --output-on-failure
```

## Verification Matrix

`.github/workflows/ci.yml` and local pre-merge checks run these three configurations:

1. Static float build with `TEMSYS_BUILD_SIM=ON` and sanitizers enabled.
2. Dynamic double build with `TEMSYS_BUILD_SIM=ON` and sanitizers enabled.
3. Stripped build with `TEMSYS_ENABLE_SAFETY_CHECKS=OFF`, `TEMSYS_ENABLE_DIAGNOSTICS=OFF`, and `TEMSYS_ENABLE_LTO=ON`.
