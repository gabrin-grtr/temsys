# `ctrl_ramp`

## Summary

N-dimensional setpoint ramp limiter and trapezoidal profile generator.

## Storage

* Instance: `ctrl_ramp_storage_t`
* Working buffer: `CTRL_RAMP_BUFFER_SIZE(dim)` elements of `temsys_real_t`

## Parameters

Unit symbols follow [Units and Conventions](../docs/user/units.md).

| Field | Unit | Domain | Default |
| :--- | :--- | :--- | :--- |
| `dim` | channels | `> 0` | required |
| `sample_period_s` | s | `> 0` | required |
| `max_rise_rate_per_s` | sig/s | `> 0` | required |
| `max_fall_rate_per_s` | sig/s | finite | defaults to `max_rise_rate_per_s` |
| `max_accel_per_s2` | sig/s² | finite | `<= 0` selects linear ramp |
| `out_min`, `out_max` | sig | `max > min` or both `0` | unbounded |

## Constraints

* Rejects non-finite targets without modifying position or velocity when `TEMSYS_ENABLE_SAFETY_CHECKS` is enabled.

## Core Functions

* Lifecycle: `ctrl_ramp_init`, `ctrl_ramp_deinit`, `ctrl_ramp_reset`
* Execution: `ctrl_ramp_process`, `ctrl_ramp_process_scalar`, `ctrl_ramp_set_value`
* Faults: `ctrl_ramp_get_fault_flags`, `ctrl_ramp_clear_fault_flags`

## Minimal Example

```c
#include "ctrl_ramp.h"

static ctrl_ramp_storage_t storage;
static temsys_real_t buf[CTRL_RAMP_BUFFER_SIZE(1)];
ctrl_ramp_config_t cfg = { .dim = 1u, .sample_period_s = 0.01f, .max_rise_rate_per_s = 5.0f, .memory_buffer = buf };
ctrl_ramp_handle_t ramp = NULL;
if (ctrl_ramp_init(&storage, &cfg, &ramp) == TEMSYS_OK) {
    temsys_real_t sp = 0.0f;
    ctrl_ramp_process_scalar(ramp, 10.0f, &sp);
    ctrl_ramp_deinit(ramp);
}
```
