# Testing

## Test Environments

* **Native C99 unit tests:** `<module>/test/test_<module>.c`, written against standard C99 (`<assert.h>`) with no external test framework.
* **SIL integration tests:** `sim/test/test_sim.c`, combining controllers, filters, observers, plants, and fault injection on host platforms.
* **Target hardware tests:** algorithm sources are hardware-agnostic C99; board-specific or SDK-specific tests (such as ESP-IDF Unity suites) belong in the downstream target application rather than inside module directories.

## Running Tests with CMake and CTest

```bash
ctest --test-dir build --output-on-failure
```

Run a single test target by name:

```bash
ctest --test-dir build -R test_<module> --output-on-failure
```

## Direct C99 Compilation

Any module test can be compiled directly without CMake:

```bash
cc -std=c99 -Icore/include -Iobs_ekf/include obs_ekf/src/obs_ekf.c obs_ekf/test/test_obs_ekf.c -lm -o test_obs_ekf && ./test_obs_ekf
```

## Verification Matrix

`.github/workflows/ci.yml` runs these configurations:

1. Static float build with `TEMSYS_BUILD_SIM=ON`, strict warnings (including `-Wdouble-promotion` and `-Wstrict-prototypes`), and sanitizers enabled.
2. Dynamic double build with `TEMSYS_BUILD_SIM=ON`, strict warnings, and sanitizers enabled.
3. Stripped build with `TEMSYS_ENABLE_SAFETY_CHECKS=OFF`, `TEMSYS_ENABLE_DIAGNOSTICS=OFF`, and `TEMSYS_ENABLE_LTO=ON`, plus an automated `nm -u` symbol check verifying zero heap allocation references (`malloc`, `calloc`, `realloc`, `free`) in static module archives.
4. Static analysis with `cppcheck` (`warning`, `performance`, and `portability` checks under C99).
5. Doxygen generation (`doxygen Doxyfile`).
