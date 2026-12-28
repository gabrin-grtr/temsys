# `ctrl_pid`

## Summary

N-dimensional parallel PID controller with anti-windup, manual transfer, and fault checks.

## Mathematical Model

$$
e[k] = r[k] - y[k]
$$

$$
u[k] = \mathrm{clamp}\left(k_p e[k] + I[k-1] - k_d \frac{y[k] - y[k-1]}{\Delta t} + f[k], u_{\min}, u_{\max}\right)
$$

$$
I[k] = \mathrm{clamp}(I[k-1] + k_i e[k] \Delta t, I_{\min}, I_{\max})
$$

## Storage

* Instance: `ctrl_pid_storage_t`
* Working buffer: `CTRL_PID_BUFFER_SIZE(dim)` elements of `temsys_real_t`

## Parameters

Unit symbols follow [Units and Conventions](../docs/user/units.md).

| Field | Unit | Domain | Default |
| :--- | :--- | :--- | :--- |
| `dim` | channels | `> 0` | required |
| `sample_period_s` | s | `> 0` | required |
| `kp`, `ki`, `kd` | ctrl/meas, ctrl/(meas·s), ctrl·s/meas | finite | `0` |
| `out_min`, `out_max` | ctrl | `out_max > out_min` or both `0` | unbounded |
| `integral_min`, `integral_max` | ctrl | `max > min` or both `0` | disabled |
| `meas_min`, `meas_max` | meas | `max > min` or both `0` | disabled |
| `stale_sample_limit` | samples | `>= 0` | `0` disables |

## Constraints

* Diagnostic getters require `TEMSYS_ENABLE_DIAGNOSTICS`.
* Runtime safety checks honor `TEMSYS_ENABLE_SAFETY_CHECKS`.

## Core Functions

* Lifecycle: `ctrl_pid_init`, `ctrl_pid_deinit`, `ctrl_pid_create`, `ctrl_pid_destroy`, `ctrl_pid_reset`
* Execution: `ctrl_pid_process`, `ctrl_pid_process_scalar`
* Tuning: `ctrl_pid_set_gains`, `ctrl_pid_set_gains_channel`, `ctrl_pid_set_limits`, `ctrl_pid_set_limits_channel`, `ctrl_pid_set_integral_limits`
* Modes and safety: `ctrl_pid_set_mode`, `ctrl_pid_get_mode`, `ctrl_pid_track_output`, `ctrl_pid_set_rate_limit`, `ctrl_pid_set_safe_output`, `ctrl_pid_set_measurement_limits`, `ctrl_pid_set_stale_detection`, `ctrl_pid_enter_safe_state`, `ctrl_pid_clear_safe_state`
* Diagnostics and faults: `ctrl_pid_get_last_output`, `ctrl_pid_get_integral`, `ctrl_pid_is_saturated`, `ctrl_pid_get_fault_flags`, `ctrl_pid_clear_fault_flags`

## Minimal Example

```c
#include "ctrl_pid.h"

static ctrl_pid_storage_t storage;
static temsys_real_t buf[CTRL_PID_BUFFER_SIZE(1)];
ctrl_pid_config_t cfg = CTRL_PID_CONFIG_DEFAULT(1u, 0.01f, 1.5f, 0.4f, 0.05f, buf);
ctrl_pid_handle_t pid = NULL;
if (ctrl_pid_init(&storage, &cfg, &pid) == TEMSYS_OK) {
    temsys_real_t u = 0.0f;
    ctrl_pid_process_scalar(pid, 10.0f, 8.2f, 0.0f, NULL, &u);
    ctrl_pid_deinit(pid);
}
```
