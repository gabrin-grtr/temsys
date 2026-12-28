# `ctrl_onoff`

## Summary

N-dimensional hysteresis controller with minimum active and inactive dwell timers.

## Storage

* Instance: `ctrl_onoff_storage_t`
* Working buffer: `CTRL_ONOFF_BUFFER_SIZE(dim)` elements of `temsys_real_t`

## Parameters

Unit symbols follow [Units and Conventions](../docs/user/units.md).

| Field | Unit | Domain | Default |
| :--- | :--- | :--- | :--- |
| `dim` | channels | `> 0` | required |
| `sample_period_s` | s | `> 0` | required |
| `hysteresis` | meas | `>= 0` | `0` |
| `min_on_time_s`, `min_off_time_s` | s | `>= 0` | `0` |
| `meas_min`, `meas_max` | meas | `max > min` or both `0` | disabled |

## Constraints

* Safe state and out-of-range measurements emit `safe_output` and return `TEMSYS_ERR_FAULT_ACTIVE`.

## Core Functions

* Lifecycle: `ctrl_onoff_init`, `ctrl_onoff_deinit`, `ctrl_onoff_reset`
* Execution: `ctrl_onoff_process`, `ctrl_onoff_process_scalar`
* Safety and faults: `ctrl_onoff_enter_safe_state`, `ctrl_onoff_clear_safe_state`, `ctrl_onoff_get_fault_flags`, `ctrl_onoff_clear_fault_flags`

## Minimal Example

```c
#include "ctrl_onoff.h"

static ctrl_onoff_storage_t storage;
static temsys_real_t buf[CTRL_ONOFF_BUFFER_SIZE(1)];
ctrl_onoff_config_t cfg = { .dim = 1u, .sample_period_s = 0.1f, .hysteresis = 2.0f, .on_output = 1.0f, .memory_buffer = buf };
ctrl_onoff_handle_t ctrl = NULL;
if (ctrl_onoff_init(&storage, &cfg, &ctrl) == TEMSYS_OK) {
    temsys_real_t u = 0.0f;
    ctrl_onoff_process_scalar(ctrl, 20.0f, 18.0f, &u);
    ctrl_onoff_deinit(ctrl);
}
```
