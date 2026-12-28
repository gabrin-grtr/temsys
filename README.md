# Temsys

Modular C library collection for signal utilities, filtering, state observation, attitude estimation, and dynamic system control. Runs on desktop Linux and embedded microcontrollers with static caller-owned storage and zero external runtime dependencies.

## Included Modules

| Module | Prefix | Description |
| :--- | :--- | :--- |
| `core` | `core` | Shared status codes, numeric types, fault flags, platform hooks, and `att_math.h` |
| `sig_utils` | `sig` | Signal conditioning (`clamp`, `deadzone`, `unwrap`, hysteresis), sensor voter, Welford stats, CUSUM, and I/Q primitives |
| `sig_spectral` | `sig` | Embedded Goertzel detector and caller-buffer static radix-2 real FFT |
| `flt_lpf` | `flt` | First-order low-pass IIR filter |
| `flt_ema` | `flt` | Exponential moving average filter |
| `flt_abg` | `flt` | Alpha-beta-gamma kinematic tracker |
| `flt_median` | `flt` | Fixed-window median filter for outlier rejection |
| `flt_biquad` | `flt` | Cascaded second-order sections (SOS) with first-order fast-path collapse |
| `flt_notch` | `flt` | Narrow-band notch filter parameterized by center frequency and Q |
| `flt_complementary` | `flt` | Direct and rate-integrating two-source complementary filter |
| `flt_diff` | `flt` | Band-limited discrete differentiator |
| `obs_kalman` | `obs` | Low-order linear Kalman observer (1D, CV, CA) with asynchronous updates and innovation gating |
| `att_madgwick` | `att` | Madgwick 6-DOF/9-DOF AHRS orientation estimator |
| `att_mahony` | `att` | Mahony 6-DOF/9-DOF AHRS orientation estimator with PI gyro-bias correction |
| `ctrl_pid` | `ctrl` | N-dimensional PID controller with anti-windup, bumpless transfer, and fault detection |
| `ctrl_imc` | `ctrl` | First-order and second-order Internal Model Control (IMC) with bumpless transfer and hot-tuning |
| `ctrl_dtc` | `ctrl` | Generic decoupled dead-time compensator (Smith predictor and mismatch filter) |
| `ctrl_onoff` | `ctrl` | Hysteresis controller with minimum ON/OFF dwell timers and safe-state handling |
| `ctrl_ramp` | `ctrl` | Asymmetric setpoint ramp limiter and trapezoidal velocity/acceleration profiler |
| `ctrl_leadlag` | `ctrl` | Tustin-discretized lead-lag phase compensator |
| `sim` | `sim` | Host-only SIL plant/sensor simulator, metrics, `sim_rls`, and `temsys_studio` ABI bridge |

## Specifications

* Language: C99
* Memory model: static allocation by default (`TEMSYS_ENABLE_DYNAMIC_ALLOC=OFF`)
* Error handling: all modules return `temsys_status_t` (`TEMSYS_OK == 0`, negative on failure) and reject non-finite inputs (`NaN` / `Inf`) without corrupting internal state
* Build system: CMake 3.16 or higher

## Building and Testing

Configure, build, and run host unit tests:

```bash
cmake -S . -B build
cmake --build build
ctest --test-dir build --output-on-failure
```

### Build Options

| Option | Default | Description |
| :--- | :--- | :--- |
| `TEMSYS_ENABLE_DYNAMIC_ALLOC` | `OFF` | Enable optional `<mod>_create` / `<mod>_destroy` heap APIs |
| `TEMSYS_USE_DOUBLE` | `OFF` | Use `double` instead of `float` for `temsys_real_t` |
| `TEMSYS_ENABLE_SAFETY_CHECKS` | `ON` | Compile runtime `NaN`/`Inf`, range, and stale-sample safety checks |
| `TEMSYS_ENABLE_DIAGNOSTICS` | `ON` | Compile non-essential diagnostic getters |
| `TEMSYS_ENABLE_GC_SECTIONS` | `ON` | Enable `-ffunction-sections -fdata-sections` and `--gc-sections` |
| `TEMSYS_ENABLE_LTO` | `OFF` | Enable link-time optimization (IPO/LTO) |
| `TEMSYS_STRICT_WARNINGS` | `ON` | Enable `-Wall -Wextra -Werror -Wpedantic -Wshadow -Wconversion` |
| `TEMSYS_ENABLE_SANITIZERS` | `OFF` | Enable ASan and UBSan on host builds |
| `TEMSYS_BUILD_SIM` | `ON` | Build the host-only `sim` module, `temsys_studio` bridge, and SIL tests |
| `TEMSYS_BUILD_<MODULE>` | `ON` | Enable or disable individual module targets |

### Integration in Specific Environments

* **CMake projects:** Link individual targets (such as `temsys::ctrl_pid`) or `temsys::all` to include every enabled module.
* **ESP-IDF:** Add the repository path to `EXTRA_COMPONENT_DIRS` in your root `CMakeLists.txt` and list the required modules in `REQUIRES`.
* **Direct source integration:** Add `core/include/` and the `include/` and `src/` directories of each selected module to your build.

## License and Contact

Distributed under the Apache-2.0 license (see [LICENSE](LICENSE)).

* Author: Gabriel Rincon (Gartur)
* Email: `gabrin.grtr@gmail.com`
* GitHub: https://github.com/gabrin-grtr
