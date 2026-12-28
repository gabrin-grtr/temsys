# `flt_complementary`

## Summary

N-dimensional complementary filter combining a slow source and a fast source.

## Mathematical Model

Direct mode:

$$
y[k] = \alpha x_{\text{fast}}[k] + (1 - \alpha) x_{\text{slow}}[k]
$$

Integrate mode:

$$
y[k] = \alpha (y[k-1] + r_{\text{fast}}[k] \Delta t) + (1 - \alpha) x_{\text{slow}}[k]
$$

## Storage

* Instance: `flt_complementary_storage_t`
* Working buffer: `FLT_COMPLEMENTARY_BUFFER_SIZE(dim)` elements of `temsys_real_t`

## Parameters

Unit symbols follow [Units and Conventions](../docs/user/units.md).

| Field | Unit | Domain | Default |
| :--- | :--- | :--- | :--- |
| `dim` | channels | `> 0` | required |
| `mode` | enum | `DIRECT` or `INTEGRATE` | `DIRECT` |
| `sample_period_s` | s | `> 0` when required | `0` |
| `alpha` | dimensionless | `[0, 1]` | ignored if `time_constant_s > 0` |
| `time_constant_s` | s | `>= 0` | `0` |

## Constraints

* `sample_period_s` must be positive in `INTEGRATE` mode or whenever `time_constant_s > 0`.

## Core Functions

* Lifecycle: `flt_complementary_init`, `flt_complementary_deinit`, `flt_complementary_reset`
* Execution: `flt_complementary_process`, `flt_complementary_process_scalar`
* Faults: `flt_complementary_get_fault_flags`, `flt_complementary_clear_fault_flags`

## Minimal Example

```c
#include "flt_complementary.h"

static flt_complementary_storage_t storage;
static temsys_real_t buf[FLT_COMPLEMENTARY_BUFFER_SIZE(1)];
flt_complementary_config_t cfg = { .dim = 1u, .mode = FLT_COMPLEMENTARY_MODE_DIRECT, .alpha = 0.9f, .memory_buffer = buf };
flt_complementary_handle_t flt = NULL;
if (flt_complementary_init(&storage, &cfg, &flt) == TEMSYS_OK) {
    temsys_real_t y = 0.0f;
    flt_complementary_process_scalar(flt, 1.0f, 1.2f, &y);
    flt_complementary_deinit(flt);
}
```
