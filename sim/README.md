# `sim`

Host-only simulation engine for closed-loop validation of controllers, filters, and observers without external runtime dependencies.

## Components

* `sim_schedule`: time-window scheduler supporting `ALWAYS`, `ONCE`, and `PERIODIC` modes
* `sim_signal`: deterministic generator for step, ramp, sine, and chirp signals
* `sim_plant`: first-order ZOH, second-order RK4, integrator, and discrete IIR plants with optional transport delay, clamping, deadzone, and load disturbances
* `sim_sensor`: deterministic `xorshift32` PRNG, Gaussian noise, bias, drift, quantization, outliers, frozen-sample dropouts, and `NaN` injection
* `sim_metrics`: online evaluator for IAE, ITAE, overshoot, settling time, steady-state error, control total variation, RMSE, and SNR gain with optional CSV export
* `sim_rls`: recursive least squares estimator for one or two parameters
* `sim_bridge`: shared C ABI bridge built as `temsys_studio` with versioned contract `sim_bridge_abi_version()`

## Building and Running Tests

```bash
cmake -S . -B build -DTEMSYS_BUILD_SIM=ON
cmake --build build
ctest --test-dir build --output-on-failure
```
