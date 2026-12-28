# `ctrl_imc`

## Summary

N-dimensional Internal Model Control controller for first-order and second-order plants.

## Mathematical Model

First-order model:

$$
G_p(s) = \frac{k_p}{\tau_p s + 1}, \qquad u[k] = u[k-1] + k_1 e[k] + k_2 e[k-1]
$$

Second-order model:

$$
G_p(s) = \frac{k_p}{a_2 s^2 + a_1 s + 1}, \qquad \Delta u[k] = k_{\Delta u} \Delta u[k-1] + k_1 e[k] + k_2 e[k-1] + k_3 e[k-2]
$$

## Storage

* Instance: `ctrl_imc_storage_t`
* Working buffer: `CTRL_IMC_BUFFER_SIZE(dim)` elements of `temsys_real_t`

## Parameters

Unit symbols follow [Units and Conventions](../docs/user/units.md).

| Field | Unit | Domain | Default |
| :--- | :--- | :--- | :--- |
| `dim` | channels | `> 0` | required |
| `order` | enum | `FIRST` or `SECOND` | `FIRST` |
| `sample_period_s` | s | `> 0` | required |
| `plant_gain` | meas/ctrl | `abs(kp) >= 1e-6` | required |
| `plant_time_constant_s` | s | `> 0` | required for `FIRST` |
| `plant_natural_freq_rad_s` | rad/s | `> 0` | optional for `SECOND` |
| `control_time_constant_s` | s | `> 0` | required |

## Constraints

* Does not model transport delay; see [Composition Patterns](../docs/user/composition.md) for pairing with `ctrl_dtc`.
* Diagnostic getters require `TEMSYS_ENABLE_DIAGNOSTICS`.

## Core Functions

* Lifecycle: `ctrl_imc_init`, `ctrl_imc_deinit`, `ctrl_imc_create`, `ctrl_imc_destroy`, `ctrl_imc_reset`
* Execution: `ctrl_imc_process`, `ctrl_imc_process_scalar`
* Tuning: `ctrl_imc_set_control_time_constant`, `ctrl_imc_set_control_time_constant_channel`, `ctrl_imc_set_limits`, `ctrl_imc_set_limits_channel`
* Modes and safety: `ctrl_imc_set_mode`, `ctrl_imc_get_mode`, `ctrl_imc_track_output`, `ctrl_imc_set_rate_limit`, `ctrl_imc_set_safe_output`, `ctrl_imc_set_measurement_limits`, `ctrl_imc_set_stale_detection`, `ctrl_imc_enter_safe_state`, `ctrl_imc_clear_safe_state`
* Diagnostics and faults: `ctrl_imc_get_last_output`, `ctrl_imc_get_last_error`, `ctrl_imc_get_gains`, `ctrl_imc_is_saturated`, `ctrl_imc_get_fault_flags`, `ctrl_imc_clear_fault_flags`

## Minimal Example

```c
#include "ctrl_imc.h"

static ctrl_imc_storage_t storage;
static temsys_real_t buf[CTRL_IMC_BUFFER_SIZE(1)];
ctrl_imc_config_t cfg = CTRL_IMC_CONFIG_DEFAULT(1u, 0.01f, 1.2f, 0.25f, 0.10f, buf);
ctrl_imc_handle_t imc = NULL;
if (ctrl_imc_init(&storage, &cfg, &imc) == TEMSYS_OK) {
    temsys_real_t u = 0.0f;
    ctrl_imc_process_scalar(imc, 5.0f, 2.3f, &u);
    ctrl_imc_deinit(imc);
}
```
