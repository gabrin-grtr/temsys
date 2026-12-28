# Testing

## Test Levels

* **Host unit tests:** located in `<module>/test/test_host/test_<module>_host.c` and executed via CTest.
* **MCU unit tests:** Unity tests in `<module>/test/test_mcu/` for ESP-IDF targets where present.
* **SIL integration tests:** located in `sim/test/test_sim_host.c`, combining controllers, filters, observers, plants, and fault injection.

## Running Host Tests

```bash
ctest --test-dir build --output-on-failure
```

Run a single test target by name:

```bash
ctest --test-dir build -R test_<module>_host --output-on-failure
```

## Local Verification Matrix

Before merging changes to `main`, verify these three configurations locally:

1. Static float build with `TEMSYS_BUILD_SIM=ON` and sanitizers enabled.
2. Dynamic double build with `TEMSYS_BUILD_SIM=ON` and sanitizers enabled.
3. Stripped build with `TEMSYS_ENABLE_SAFETY_CHECKS=OFF`, `TEMSYS_ENABLE_DIAGNOSTICS=OFF`, and `TEMSYS_ENABLE_LTO=ON`.

CI (`.github/workflows/ci.yml`) currently runs static float with simulation and sanitizers, and dynamic float with strict warnings.
