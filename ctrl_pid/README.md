# `ctrl_pid`

N-dimensional parallel PID controller with anti-windup, independent integral limits, manual transfer, and safety checks.

## Mathematical Model

For each channel at sample $k$ with period $\Delta t$:

$$
e[k] = r[k] - y[k]
$$

$$
u[k] = \mathrm{clamp}\big(k_p e[k] + I[k-1] - k_d \frac{y[k] - y[k-1]}{\Delta t} + f[k], u_{\min}, u_{\max}\big)
$$

$$
I[k] = \mathrm{clamp}(I[k-1] + k_i e[k] \Delta t, I_{\min}, I_{\max})
$$

Integration pauses when $u[k]$ saturates in the same direction as $e[k]$. Passing `observer_derivatives` replaces the finite-difference derivative term.

## Specifications

* **Storage:** `ctrl_pid_storage_t` and `CTRL_PID_BUFFER_SIZE(dim)` elements of type `temsys_real_t`
* **Modes:** `CTRL_PID_MODE_AUTO` and `CTRL_PID_MODE_MANUAL` with `ctrl_pid_track_output()`
* **Safety:** output saturation, slew-rate limiting, integral clamping, measurement bounds, per-channel stale-sample detection, and safe-state latching
* **Diagnostics:** optional read-only getters guarded by `TEMSYS_ENABLE_DIAGNOSTICS`

## Core API

* `ctrl_pid_init(storage, config, &pid)`: initialize instance using caller-allocated storage
* `ctrl_pid_deinit(pid)`: mark instance uninitialized
* `ctrl_pid_reset(pid)`: clear integral accumulators, history, stale counters, and fault flags
* `ctrl_pid_process(pid, setpoints, measurements, feedforwards, observer_derivatives, out_control_signals)`: compute one sample for all channels
* `ctrl_pid_process_scalar(pid, setpoint, measurement, feedforward, observer_derivative, &out_control_signal)`: single-channel variant for `dim == 1`
* `ctrl_pid_set_gains(pid, kp, ki, kd)` and `ctrl_pid_set_gains_channel(pid, ch, kp, ki, kd)`: update gains at runtime
* `ctrl_pid_set_limits(pid, out_min, out_max)` and `ctrl_pid_set_limits_channel(pid, ch, out_min, out_max)`: update saturation bounds
* `ctrl_pid_set_integral_limits(pid, integral_min, integral_max)`: configure independent integral clamping
* `ctrl_pid_set_rate_limit(pid, max_rate_per_s)` and `ctrl_pid_set_safe_output(pid, safe_output)`: update safety parameters
* `ctrl_pid_set_measurement_limits(pid, meas_min, meas_max)`: configure measurement validity bounds
* `ctrl_pid_set_stale_detection(pid, sample_limit, epsilon)`: configure stale-sample detection
* `ctrl_pid_set_mode(pid, mode)` and `ctrl_pid_get_mode(pid, &mode)`: switch operating mode
* `ctrl_pid_track_output(pid, manual_outputs, setpoints, measurements)`: preload state for manual to automatic transfer
* `ctrl_pid_enter_safe_state(pid)` and `ctrl_pid_clear_safe_state(pid)`: control safe-state latching
* `ctrl_pid_get_fault_flags(pid, &flags)` and `ctrl_pid_clear_fault_flags(pid)`: read or clear fault flags
* `ctrl_pid_get_last_output`, `ctrl_pid_get_integral`, and `ctrl_pid_is_saturated`: diagnostic getters

## Quick Start

```c
#include "ctrl_pid.h"

static ctrl_pid_storage_t pid_storage;
static temsys_real_t pid_buffer[CTRL_PID_BUFFER_SIZE(1)];

ctrl_pid_config_t cfg = CTRL_PID_CONFIG_DEFAULT(1, 0.01f, 1.5f, 0.4f, 0.05f, pid_buffer);
cfg.out_min = -100.0f;
cfg.out_max = 100.0f;

ctrl_pid_handle_t pid = NULL;
if (ctrl_pid_init(&pid_storage, &cfg, &pid) == TEMSYS_OK) {
    temsys_real_t u = 0.0f;
    ctrl_pid_process_scalar(pid, 10.0f, 8.2f, 0.0f, NULL, &u);
    ctrl_pid_deinit(pid);
}
```
