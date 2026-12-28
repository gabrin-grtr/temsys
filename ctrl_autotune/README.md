# `ctrl_autotune`

## Summary

Non-blocking relay feedback and open-loop FOPDT step-response autotuner for commissioning `ctrl_pid`, `ctrl_imc`, and `ctrl_dtc`.

## Mathematical Model

In `RELAY` mode, ultimate gain is estimated from the describing function of a relay with half-amplitude $d$ and average oscillation amplitude $a$:

$$
K_u = \frac{4 d}{\pi a}
$$

In `STEP_FOPDT` mode, plant gain $K$, time constant $\tau$, and dead time $\theta$ are computed from the 28.3% and 63.2% step-response crossing times:

$$
K = \frac{\Delta y}{\Delta u}, \qquad \tau = 1.5 (t_{63} - t_{28}), \qquad \theta = \max(0, t_{63} - \tau - \tau_f)
$$

## Storage

* Instance: `ctrl_autotune_storage_t`

## Parameters

Unit symbols follow [Units and Conventions](../docs/user/units.md).

| Field | Unit | Domain | Default |
| :--- | :--- | :--- | :--- |
| `method` | — | `RELAY` or `STEP_FOPDT` | `RELAY` |
| `rule` | — | `IMC_LAMBDA`, `TYREUS_LUYBEN`, `ZN_PI`, or `ZN_PID` | `IMC_LAMBDA` |
| `sample_period_s` | s | `> 0` | required |
| `setpoint` | meas | finite | `0` |
| `bias_output` | ctrl | finite | `0` |
| `output_step` | ctrl | `> 0` | required |
| `hysteresis` | meas | `>= 0` | `0` |
| `filter_tau_s` | s | `>= 0` | `0` disables filter |
| `safe_output` | ctrl | finite | `0` |
| `out_min`, `out_max` | ctrl | `max > min` or both `0` | unbounded |
| `meas_min`, `meas_max` | meas | `max > min` or both `0` | disabled |
| `timeout_s` | s | `> 0` | required |
| `closed_loop_tau_s` | s | `>= 0` | `0` auto-selects |
| `settle_band_ratio` | dimensionless | `>= 0` | `0` selects `0.01` |
| `settle_hold_s` | s | `>= 0` | `0` selects `10 * sample_period_s` |
| `min_cycles` | cycles | `>= 0` | `0` selects `4` |

## Constraints

* Discards the first relay oscillation cycle as startup transient.
* Emits `safe_output` and transitions to `ABORTED` or `TIMEOUT` on non-finite inputs, measurement range faults, or timeout expiration.

## Core Functions

* Lifecycle: `ctrl_autotune_init`, `ctrl_autotune_deinit`, `ctrl_autotune_create`, `ctrl_autotune_destroy`, `ctrl_autotune_reset`
* Execution: `ctrl_autotune_start`, `ctrl_autotune_abort`, `ctrl_autotune_step`
* Inspection and faults: `ctrl_autotune_get_state`, `ctrl_autotune_get_result`, `ctrl_autotune_get_fault_flags`, `ctrl_autotune_clear_fault_flags`

## Minimal Example

```c
#include "ctrl_autotune.h"

static ctrl_autotune_storage_t storage;
ctrl_autotune_config_t cfg = {
    .method = CTRL_AUTOTUNE_METHOD_STEP_FOPDT,
    .rule = CTRL_AUTOTUNE_RULE_IMC_LAMBDA,
    .sample_period_s = 0.02f,
    .output_step = 2.0f,
    .timeout_s = 20.0f
};
ctrl_autotune_handle_t tuner = NULL;
if (ctrl_autotune_init(&storage, &cfg, &tuner) == TEMSYS_OK) {
    ctrl_autotune_start(tuner);
    temsys_real_t u = 0.0f;
    ctrl_autotune_state_t state = CTRL_AUTOTUNE_STATE_IDLE;
    ctrl_autotune_step(tuner, 0.0f, &u, &state);
    ctrl_autotune_deinit(tuner);
}
```
