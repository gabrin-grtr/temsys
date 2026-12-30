# Changelog

All notable changes to this project are documented in this file.

The format follows [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [0.7.0] - 2026-12-28

### Added

* `obs_ekf`: square-root Extended Kalman Filter up to six states using scaled Givens QR covariance prediction, Potter's square-root sequential scalar update, and innovation gating.
* Delayed measurement fusion in `obs_kalman` via `obs_kalman_update_delayed()` and optional circular history storage (`OBS_KALMAN_HISTORY_BUFFER_SIZE`).
* Automated zero-heap symbol verification (`nm -u`) on static libraries and a `cppcheck` static analysis job in `.github/workflows/ci.yml`.
* `obs_ekf` and `ctrl_autotune` benchmarks plus `--json` output in `sim/bench/bench_host.c`, and SIL tests for nonlinear EKF tracking and delayed Kalman fusion in `sim/test/test_sim.c`.

### Fixed

* `sig_utils`: replaced unbounded loop in `sig_utils_wrap_pi` with O(1) modular reduction, preserved `NaN` in `sig_utils_deadzone`, added overflow-safe scaling in `sig_utils_envelope` and `sig_utils_stats_update`, and switched `sig_utils_unwrap_step` to integer turn tracking.
* `flt_abg`: fixed Kalata `gamma` factor in statistical mode and added full Jury stability validation in direct mode.
* `core/include/att_math.h` and `core/include/temsys_types.h`: added gimbal-lock handling in `att_math_quat_to_euler_rad`, scaled `att_math_quat_normalize`, converted `TEMSYS_CLAMP` to a single-evaluation inline function, and ensured standalone ISO C99 compilation of `temsys_config.h`.
* `sig_spectral`, `flt_biquad`, `flt_lpf`, `att_madgwick`, `ctrl_ramp`, `ctrl_autotune`, and `sim`: fixed Goertzel DC/Nyquist scaling and RFFT `NaN` peak detection, added Jury pole checks, Nyquist cutoff validation, right-handed remap validation, discrete trapezoidal braking, adaptive FOPDT settling, RLS zero-excitation covariance freeze, and reduced `sim_bridge` stack usage.

### Changed

* Replaced byte-array `*_storage_t` casts across all 22 stateful modules with strict-aliasing-compliant concrete storage structs sized to the active precision and packed by field alignment.
* Added `-Wdouble-promotion` and `-Wstrict-prototypes` to `TEMSYS_STRICT_WARNINGS` and resolved float-to-double promotion warnings.
* Removed ESP-IDF Unity test adapters (`test_mcu/`) from algorithm modules and flattened native C99 unit tests to `<module>/test/test_<module>.c` and `sim/test/test_sim.c`.
* Synchronized `TEMSYS_VERSION_*` macros, `CMakeLists.txt`, `Doxyfile`, and all `idf_component.yml` manifests to `0.7.0`.

## [0.6.0] - 2026-12-28

### Added

* `ctrl_autotune`: relay feedback and open-loop FOPDT step-response autotuner outputting tuning parameters for `ctrl_pid`, `ctrl_imc`, and `ctrl_dtc`, with hysteresis, optional measurement filtering, safety bounds, and timeout fallback.
* `sim/include/sim_interface.h` and `sim/src/sim_runner.c`: `sim_controller_if_t` and `sim_estimator_if_t` interfaces with `sim_run_closed_loop()` supporting `dt` jitter and CSV trace output.
* Burst dropout configuration (`dropout_burst_min`, `dropout_burst_max`) and independent measurement bus latency (`latency_samples`, `SIM_SENSOR_LATENCY_BUFFER_SIZE`) in `sim_sensor`.
* `sim_metrics_write_json()` in `sim_metrics` for structured regression reports.
* End-to-end SIL commissioning and interchangeable-controller tests in `sim/test/test_sim_host.c`.

### Changed

* Synchronized `TEMSYS_VERSION_*` macros, `CMakeLists.txt`, `Doxyfile`, and all `idf_component.yml` manifests to `0.6.0`.

## [0.5.1] - 2026-12-28

### Changed

* Reorganized `docs/user/units.md` into homogeneous sections (`Fixed Units`, `Signal-Dependent Symbols`, `Counts and Dimensionless Quantities`, and `Compound Units`), replacing `token` with `unit symbol` / `notation` and removing the exclusive SI reference.
* Moved Markdown and C header formatting rules from `docs/user/units.md` to `docs/dev/documentation-standards.md` and updated `llms.txt`.
* Removed C language types (`enum`, `struct`, and `array`) from `Unit` columns across module `README.md` tables (`att_madgwick`, `ctrl_dtc`, `ctrl_imc`, `flt_abg`, `flt_biquad`, `flt_complementary`, `flt_ema`, `flt_lpf`, and `obs_kalman`).
* Clarified `obs_kalman` `initial_cov` diagonal units in `obs_kalman/README.md` and `obs_kalman/include/obs_kalman.h`, and expanded `sim/README.md` into per-component parameter tables covering `sim_schedule`, `sim_signal`, `sim_plant`, `sim_sensor`, `sim_metrics`, and `sim_rls`.
* Added `TEMSYS_BUILD_BENCHMARKS` to `docs/user/build-options.md`.
* Synchronized `TEMSYS_VERSION_*` macros, `CMakeLists.txt`, `Doxyfile`, and all `idf_component.yml` manifests to `0.5.1`.

## [0.5.0] - 2026-12-28

### Added

* `sig_utils`: inline conditioning helpers, angle unwrapping, Welford statistics, redundant sensor voting, CUSUM event detection, and I/Q phase and frequency primitives.
* `sig_spectral`: Goertzel tone detector and static radix-2 real FFT.
* Filtering modules: `flt_median`, `flt_biquad`, `flt_notch`, `flt_complementary`, and `flt_diff`.
* Estimation and attitude modules: `obs_kalman`, `att_mahony`, and `core/include/att_math.h`.
* Control modules: `ctrl_dtc`, `ctrl_onoff`, `ctrl_ramp`, `ctrl_leadlag`, and second-order model support in `ctrl_imc`.
* Compile-time options `TEMSYS_ENABLE_SAFETY_CHECKS`, `TEMSYS_ENABLE_DIAGNOSTICS`, `TEMSYS_ENABLE_GC_SECTIONS`, and `TEMSYS_ENABLE_LTO`.
* `sim_rls` estimator, multi-module SIL integration and combined-fault stress tests in `sim/test/test_sim_host.c`, and optional host benchmarks via `TEMSYS_BUILD_BENCHMARKS`.
* Private headers under `src/*_priv.h` and optional `*_create` / `*_destroy` wrappers across the 11 opaque-handle modules added in this release, plus `IDF_VER`-guarded Unity adapters under `test/test_mcu/`.
* Unit glossary in `docs/user/units.md`, guides under `docs/user/` and `docs/dev/`, `Doxyfile`, `AGENTS.md`, and `llms.txt`.

### Changed

* **BREAKING:** Standardized the 3–4 letter prefix registry by renaming `filter_lpf`, `filter_ema`, and `filter_abg` to `flt_lpf`, `flt_ema`, and `flt_abg`.
* **BREAKING:** Migrated `att_madgwick` to `temsys_real_t` and shared `att_quat_t` / `att_euler_t` types from `core/include/att_math.h`.
* **BREAKING:** Removed unused `v0.1` status aliases (`*_status_t`, `*_OK`, `*_ERR_*`) and `flt_abg` typedef aliases (`flt_abg_*_nd_t`, `flt_abg_*_1d_t`).
* Unified unit tokens and notation across module `README.md` parameter tables and public `.h` Doxygen annotations (`meas`, `ctrl`, `sig`, SI units, and compound notation).
* Updated `.github/workflows/ci.yml` to run static `float` with sanitizers, dynamic `double` with sanitizers, stripped LTO, and Doxygen checks.
* Removed duplicate module-level `LICENSE` and `.gitignore` files and normalized `idf_component.yml` descriptions.
* Synchronized `TEMSYS_VERSION_*` macros, `CMakeLists.txt`, `Doxyfile`, and all `idf_component.yml` manifests to `0.5.0`.

## [0.4.0] - 2026-12-27

### Added

* `TEMSYS_FAULT_OUT_OF_RANGE` sticky fault flag in `core/include/temsys_types.h`.
* Bumpless manual/automatic transfer in `ctrl_pid` and `ctrl_imc` (`*_mode_t`, `*_set_mode`, `*_get_mode`, `*_track_output`).
* Independent integral accumulator clamping (`integral_min`, `integral_max`, `ctrl_pid_set_integral_limits`) in `ctrl_pid`.
* Measurement plausibility bounds (`meas_min`, `meas_max`, `*_set_measurement_limits`), per-channel stale/frozen sensor detection (`stale_sample_limit`, `stale_sample_epsilon`, `*_set_stale_detection`), and optional automatic safe-state latching (`auto_safe_on_fault`) in `ctrl_pid` and `ctrl_imc`.
* Hot-tuning and diagnostic APIs in `ctrl_imc`: `ctrl_imc_set_limits_channel`, `ctrl_imc_set_control_time_constant`, `ctrl_imc_set_control_time_constant_channel`, `ctrl_imc_get_last_error`, and `ctrl_imc_get_gains`.
* Host unit tests covering integral limits, bumpless transfer, hot-tuning, stale-sample faults, and out-of-range recovery.

### Changed

* Expanded caller-owned buffer and storage macros (`CTRL_PID_BUFFER_SIZE`, `CTRL_IMC_BUFFER_SIZE`, `CTRL_PID_STORAGE_BYTES`, `CTRL_IMC_STORAGE_BYTES`) to hold per-channel safety and tuning state without heap allocation.
* Updated CMake project version and all `idf_component.yml` manifests to `0.4.0`.

## [0.3.0] - 2026-12-27

### Added

* Host-only simulation and SIL evaluation module (`sim/`, enabled via `-DTEMSYS_BUILD_SIM=ON`) with caller-owned static storage and zero external runtime dependencies.
* Unified time-window scheduler (`sim_schedule.h`) supporting `ALWAYS`, `ONCE`, and `PERIODIC` modes for disturbances and sensor faults.
* Deterministic excitation generator (`sim_signal`) supporting `STEP`, `RAMP`, `SINE`, and `CHIRP` waveforms.
* Discrete plant models (`sim_plant`): first-order ZOH, second-order RK4, pure integrator, and general discrete IIR (`B(z)/A(z)`) with transport delay, actuator clamping, deadzone, and scheduled load disturbances.
* Sensor degradation model (`sim_sensor`) with deterministic `xorshift32` PRNG, Gaussian noise, bias, linear drift, quantization, outliers, frozen-sample dropouts, and scheduled `NaN` injection.
* Constant-memory online metrics evaluator (`sim_metrics`) computing IAE, ITAE, overshoot, settling time, steady-state error, control total variation (TV), RMSE, SNR gain, and optional CSV export.
* Shared C ABI bridge (`sim_bridge.h`, `sim_bridge.c`, target `temsys_studio`) with explicit binary contract versioning (`sim_bridge_abi_version()`) for external analysis tools.
* Host integration test suite (`test_sim_host`) covering all plant, sensor, disturbance, fault, and metric paths.

### Changed

* **BREAKING:** Renamed the project and public namespace from `CSC` (`csc_*`, `CSC_*`, `csc::*`) to **Temsys** (`temsys_*`, `TEMSYS_*`, `temsys::*`, `core/include/temsys_*.h`).
* Enabled `TEMSYS_BUILD_SIM=ON` under sanitizers in `.github/workflows/ci.yml` to verify simulation and bridge targets alongside the core library.
* Updated CMake project version and all `idf_component.yml` manifests to `0.3.0`.

## [0.2.0] - 2026-12-15

### Added

* Shared header-only `core/` module (`temsys_config.h`, `temsys_types.h`, `temsys_port.h`) providing unified `temsys_status_t`, `temsys_real_t`, `temsys_fault_flags_t`, `TEMSYS_STATIC_ASSERT`, and optional platform hooks.
* Modular CMake build options (`TEMSYS_BUILD_<MODULE>`, `TEMSYS_ENABLE_DYNAMIC_ALLOC`, `TEMSYS_USE_DOUBLE`, `TEMSYS_STRICT_WARNINGS`, `TEMSYS_ENABLE_SANITIZERS`) and `temsys::all` meta-target.
* Quick-start default configuration macros (`*_CONFIG_DEFAULT`, `FILTER_LPF_CONFIG_CUTOFF`, `FILTER_EMA_CONFIG_WINDOW`) and zero-initialized defaults across modules.
* Non-finite input protection (`TEMSYS_ERR_NON_FINITE`, `TEMSYS_FAULT_NON_FINITE_INPUT`) across all six modules without corrupting internal filter or controller state.
* Controller safety and telemetry APIs in `ctrl_pid` and `ctrl_imc`: slew-rate limiting (`max_rate_per_s`), explicit safe-state fallback (`enter_safe_state`, `clear_safe_state`, `safe_output`), and read-only diagnostic getters.
* Fault flag getters (`*_get_fault_flags`, `*_clear_fault_flags`) in `filter_lpf`, `filter_ema`, `filter_abg`, and `att_madgwick`.
* Dual static and dynamic CI matrix with AddressSanitizer and UndefinedBehaviorSanitizer in `.github/workflows/ci.yml`.

### Changed

* **BREAKING:** `<mod>_init()` across all six modules now requires caller-owned `<mod>_storage_t` and `memory_buffer` (where applicable), eliminating dynamic heap allocation in the default build.
* **BREAKING:** Renamed `feedbacks` to `measurements` in `ctrl_imc_process()` and `ctrl_imc_process_scalar()`.
* Moved optional heap allocation to `<mod>_create()` and `<mod>_destroy()`, compiled only when `TEMSYS_ENABLE_DYNAMIC_ALLOC=1`.
* Updated all `README.md` files, `idf_component.yml` manifests, and Unity MCU tests to `0.2.0`.

## [0.1.0] - 2026-12-14

### Added

* Initial C release with `filter_lpf`, `filter_ema`, `filter_abg`, `att_madgwick`, `ctrl_pid`, and `ctrl_imc`.
* Host unit tests via CMake/CTest and ESP-IDF component integration.
