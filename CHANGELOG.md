# Changelog

All notable changes to this project are documented in this file.

The format follows [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [0.5.0] - 2026-12-27

### Added

* Signal utility modules (`sig_utils`, `sig_spectral`): inline conditioning (`clamp`, `deadzone`, `wrap_pi`, hysteresis), angle unwrapper, constant-memory Welford statistics, 2–8 channel redundant sensor voter, two-sided CUSUM event detector, I/Q quadrature/envelope/instantaneous-frequency primitives, Goertzel single-frequency detector, and caller-buffer static radix-2 real FFT.
* Filtering suite (`flt_median`, `flt_biquad`, `flt_notch`, `flt_complementary`, `flt_diff`): fixed-window median outlier rejection, cascaded second-order sections with init-time first-order fast-path dispatch, narrow-band frequency/Q notch wrapper, direct and rate-integrating complementary fusion, and band-limited discrete differentiator.
* State observer and attitude suite (`obs_kalman`, `att_mahony`, `core/include/att_math.h`): low-order linear Kalman observer (1D, CV, CA) with separated asynchronous `predict(dt)`/`update(z, R)`, Joseph-form covariance stability, and innovation gating; Mahony 6-DOF/9-DOF AHRS with PI gyro-bias correction; shared pure quaternion/Euler/rotation-matrix helpers.
* Control and compensation suite (`ctrl_dtc`, `ctrl_onoff`, `ctrl_ramp`, `ctrl_leadlag`, and second-order `ctrl_imc`): generic decoupled dead-time compensator (Smith predictor and mismatch filter), hysteresis controller with minimum dwell timers, asymmetric ramp limiter and trapezoidal profiler, Tustin lead-lag compensator, and `CTRL_IMC_ORDER_SECOND` support in `ctrl_imc`.
* Compile-time optimization switches in `core/include/temsys_config.h` and `CMakeLists.txt`: `TEMSYS_ENABLE_SAFETY_CHECKS`, `TEMSYS_ENABLE_DIAGNOSTICS`, `TEMSYS_ENABLE_GC_SECTIONS`, and `TEMSYS_ENABLE_LTO`.
* Lightweight 1–2 parameter Recursive Least Squares (`sim_rls`) and multi-module SIL integration tests in `sim/test/test_sim_host.c`.

### Changed

* **BREAKING:** Standardized the canonical 3–4 letter prefix registry (`sig`, `flt`, `obs`, `att`, `ctrl`, `sim`) by renaming `filter_lpf`, `filter_ema`, and `filter_abg` to `flt_lpf`, `flt_ema`, and `flt_abg`.
* Synchronized `TEMSYS_VERSION_*` macros in `core/include/temsys_config.h`, `CMakeLists.txt`, and all `idf_component.yml` manifests to `0.5.0`.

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
* Discrete plant models (`sim_plant`): first-order ZOH, second-order RK4, pure integrator, and general discrete IIR ($B(z)/A(z)$) with transport delay, actuator clamping, deadzone, and scheduled load disturbances.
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
