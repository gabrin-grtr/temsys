# `ctrl_leadlag`

## Summary

N-dimensional lead-lag compensator.

## Mathematical Model

$$
C(s) = K \frac{\tau_z s + 1}{\tau_p s + 1}
$$

## Storage

* Instance: `ctrl_leadlag_storage_t`
* Working buffer: `CTRL_LEADLAG_BUFFER_SIZE(dim)` elements of `temsys_real_t`

## Parameters

Unit symbols follow [Units and Conventions](../docs/user/units.md).

| Field | Unit | Domain | Default |
| :--- | :--- | :--- | :--- |
| `dim` | channels | `> 0` | required |
| `sample_period_s` | s | `> 0` | required |
| `gain` | dimensionless | finite | `0` |
| `tau_zero_s`, `tau_pole_s` | s | `>= 0` | `0` |
| `out_min`, `out_max` | sig | `max > min` or both `0` | unbounded |

## Constraints

* Rejects non-finite inputs without modifying state when `TEMSYS_ENABLE_SAFETY_CHECKS` is enabled.

## Core Functions

* Lifecycle: `ctrl_leadlag_init`, `ctrl_leadlag_deinit`, `ctrl_leadlag_reset`
* Execution: `ctrl_leadlag_process`, `ctrl_leadlag_process_scalar`
* Faults: `ctrl_leadlag_get_fault_flags`, `ctrl_leadlag_clear_fault_flags`

## Minimal Example

```c
#include "ctrl_leadlag.h"

static ctrl_leadlag_storage_t storage;
static temsys_real_t buf[CTRL_LEADLAG_BUFFER_SIZE(1)];
ctrl_leadlag_config_t cfg = { .dim = 1u, .sample_period_s = 0.01f, .gain = 2.0f, .tau_zero_s = 0.2f, .tau_pole_s = 0.05f, .memory_buffer = buf };
ctrl_leadlag_handle_t ctrl = NULL;
if (ctrl_leadlag_init(&storage, &cfg, &ctrl) == TEMSYS_OK) {
    temsys_real_t u = 0.0f;
    ctrl_leadlag_process_scalar(ctrl, 1.0f, &u);
    ctrl_leadlag_deinit(ctrl);
}
```
