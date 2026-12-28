# Temsys

Modular C library collection for signal conditioning, filtering, state observation, attitude estimation, and feedback control. Targets desktop Linux and embedded microcontrollers with caller-owned static storage and no external runtime dependencies.

## Included Modules

| Module | Prefix | Description |
| :--- | :--- | :--- |
| `core` | `core` | Status codes, numeric types, fault flags, platform hooks, and `att_math.h` |
| `sig_utils` | `sig` | Signal conditioning, angle unwrapping, Welford statistics, sensor voting, CUSUM detection, and I/Q primitives |
| `sig_spectral` | `sig` | Goertzel tone detector and static radix-2 real FFT |
| `flt_lpf` | `flt` | First-order low-pass IIR filter |
| `flt_ema` | `flt` | Exponential moving average filter |
| `flt_abg` | `flt` | Alpha-beta-gamma kinematic tracker |
| `flt_median` | `flt` | Fixed-window median filter |
| `flt_biquad` | `flt` | Cascaded second-order sections IIR filter |
| `flt_notch` | `flt` | Biquad notch filter parameterized by frequency and Q |
| `flt_complementary` | `flt` | Two-source complementary filter |
| `flt_diff` | `flt` | Filtered discrete differentiator |
| `obs_kalman` | `obs` | Linear Kalman observer for 1D, constant-velocity, and constant-acceleration models |
| `att_madgwick` | `att` | Madgwick 6-DOF and 9-DOF AHRS estimator |
| `att_mahony` | `att` | Mahony 6-DOF and 9-DOF AHRS estimator with PI bias correction |
| `ctrl_pid` | `ctrl` | N-dimensional PID controller with anti-windup, manual transfer, and fault checks |
| `ctrl_imc` | `ctrl` | First-order and second-order Internal Model Control controller |
| `ctrl_dtc` | `ctrl` | Decoupled dead-time compensator with Smith predictor and mismatch filter |
| `ctrl_onoff` | `ctrl` | Hysteresis controller with minimum dwell timers |
| `ctrl_ramp` | `ctrl` | Asymmetric ramp limiter and trapezoidal profile generator |
| `ctrl_leadlag` | `ctrl` | Tustin lead-lag compensator |
| `sim` | `sim` | Host simulation suite, `sim_rls`, metrics, and `temsys_studio` ABI bridge |

## Specifications

* Language: C99
* Memory model: static caller-allocated storage by default
* Error handling: functions return `temsys_status_t`, where `TEMSYS_OK` is 0 and negative values indicate errors
* Build system: CMake 3.16 or higher

## Building and Testing

```bash
cmake -S . -B build
cmake --build build
ctest --test-dir build --output-on-failure
```

### Build Options

| Option | Default | Description |
| :--- | :--- | :--- |
| `TEMSYS_ENABLE_DYNAMIC_ALLOC` | `OFF` | Enable heap-allocated create and destroy APIs where supported |
| `TEMSYS_USE_DOUBLE` | `OFF` | Select `double` instead of `float` for `temsys_real_t` |
| `TEMSYS_ENABLE_SAFETY_CHECKS` | `ON` | Enable runtime non-finite, range, and stale-sample checks |
| `TEMSYS_ENABLE_DIAGNOSTICS` | `ON` | Enable optional read-only diagnostic getters |
| `TEMSYS_ENABLE_GC_SECTIONS` | `ON` | Compile with function and data sections for linker garbage collection |
| `TEMSYS_ENABLE_LTO` | `OFF` | Enable link-time optimization |
| `TEMSYS_STRICT_WARNINGS` | `ON` | Enable `-Wall -Wextra -Werror -Wpedantic -Wshadow -Wconversion` |
| `TEMSYS_ENABLE_SANITIZERS` | `OFF` | Enable ASan and UBSan on host builds |
| `TEMSYS_BUILD_SIM` | `ON` | Build the host `sim` module, `temsys_studio` bridge, and integration tests |
| `TEMSYS_BUILD_<MODULE>` | `ON` | Enable or disable individual module targets |

### Integration

* **CMake projects:** Link individual targets such as `temsys::ctrl_pid`, or link `temsys::all` for all enabled modules.
* **ESP-IDF:** Add the repository path to `EXTRA_COMPONENT_DIRS` and list required modules in `REQUIRES`.
* **Direct source integration:** Add `core/include/` along with the `include/` and `src/` directories of each selected module.

## License and Contact

Distributed under the Apache-2.0 license. See [LICENSE](LICENSE).

* Author: Gabriel Rincon (Gartur)
* Email: `gabrin.grtr@gmail.com`
* GitHub: https://github.com/gabrin-grtr
