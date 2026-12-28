# `flt_diff`

## Summary

N-dimensional filtered discrete differentiator.

## Mathematical Model

$$
d[k] = a d[k-1] + b (x[k] - x[k-1]), \qquad a = \frac{\tau_d}{\tau_d + \Delta t}, \quad b = \frac{1}{\tau_d + \Delta t}
$$

## Storage

* Instance: `flt_diff_storage_t`
* Working buffer: `FLT_DIFF_BUFFER_SIZE(dim)` elements of `temsys_real_t`

## Parameters

Unit symbols follow [Units and Conventions](../docs/user/units.md).

| Field | Unit | Domain | Default |
| :--- | :--- | :--- | :--- |
| `dim` | channels | `> 0` | required |
| `sample_period_s` | s | `> 0` | required |
| `filter_tau_s` | s | `>= 0` | `0` selects raw difference |

## Constraints

* Emits `0` on the first sample after initialization or reset.

## Core Functions

* Lifecycle: `flt_diff_init`, `flt_diff_deinit`, `flt_diff_reset`
* Execution: `flt_diff_process`, `flt_diff_process_scalar`
* Faults: `flt_diff_get_fault_flags`, `flt_diff_clear_fault_flags`

## Minimal Example

```c
#include "flt_diff.h"

static flt_diff_storage_t storage;
static temsys_real_t buf[FLT_DIFF_BUFFER_SIZE(1)];
flt_diff_config_t cfg = { .dim = 1u, .sample_period_s = 0.01f, .filter_tau_s = 0.05f, .memory_buffer = buf };
flt_diff_handle_t flt = NULL;
if (flt_diff_init(&storage, &cfg, &flt) == TEMSYS_OK) {
    temsys_real_t d = 0.0f;
    flt_diff_process_scalar(flt, 1.0f, &d);
    flt_diff_deinit(flt);
}
```
