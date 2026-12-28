# `ctrl_dtc`

## Summary

Dead-time compensator implementing a Smith predictor with an optional first-order mismatch filter.

## Storage

* Instance: `ctrl_dtc_storage_t`
* Delay buffer: `CTRL_DTC_BUFFER_SIZE(delay_steps)` elements of `temsys_real_t`

## Parameters

Unit symbols follow [Units and Conventions](../docs/user/units.md).

| Field | Unit | Domain | Default |
| :--- | :--- | :--- | :--- |
| `model` | enum | `FIRST_ORDER` or `SECOND_ORDER` | required |
| `sample_period_s` | s | `> 0` | required |
| `plant_gain` | meas/ctrl | finite | required |
| `delay_steps` | samples | `>= 0` | required |
| `mismatch_filter_tau_s` | s | `>= 0` | `0` disables filter |

## Constraints

* Call `ctrl_dtc_update_control()` with the actual saturated actuator output applied to the plant.

## Core Functions

* Lifecycle: `ctrl_dtc_init`, `ctrl_dtc_deinit`, `ctrl_dtc_reset`
* Execution: `ctrl_dtc_compensate`, `ctrl_dtc_update_control`, `ctrl_dtc_get_model_output`
* Faults: `ctrl_dtc_get_fault_flags`, `ctrl_dtc_clear_fault_flags`

## Minimal Example

```c
#include "ctrl_dtc.h"

static ctrl_dtc_storage_t storage;
static temsys_real_t delay_buf[CTRL_DTC_BUFFER_SIZE(10)];
ctrl_dtc_config_t cfg = {
    .model = CTRL_DTC_MODEL_FIRST_ORDER,
    .sample_period_s = 0.02f,
    .plant_gain = 1.5f,
    .plant_time_constant_s = 0.3f,
    .delay_steps = 10u,
    .delay_buffer = delay_buf
};
ctrl_dtc_handle_t dtc = NULL;
if (ctrl_dtc_init(&storage, &cfg, &dtc) == TEMSYS_OK) {
    temsys_real_t y_comp = 0.0f;
    ctrl_dtc_compensate(dtc, 0.0f, &y_comp);
    ctrl_dtc_update_control(dtc, 1.0f);
    ctrl_dtc_deinit(dtc);
}
```
