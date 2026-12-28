# `flt_ema`

## Summary

N-dimensional exponential moving average filter.

## Mathematical Model

$$
S[k] = \alpha Y[k] + (1 - \alpha) S[k-1]
$$

$$
\alpha = \frac{2}{N + 1}
$$

## Storage

* Instance: `flt_ema_storage_t`
* Working buffer: `FLT_EMA_BUFFER_SIZE(dim)` elements of `temsys_real_t`

## Parameters

Unit symbols follow [Units and Conventions](../docs/user/units.md).

| Field | Unit | Domain | Default |
| :--- | :--- | :--- | :--- |
| `dim` | channels | `> 0` | required |
| `mode` | enum | `ALPHA` or `WINDOW` | `FLT_EMA_INIT_ALPHA` |
| `alpha` | dimensionless | `(0, 1]` | required in `ALPHA` |
| `window_samples` | samples | `>= 1` | required in `WINDOW` |

## Constraints

* Rejects non-finite samples without modifying state when `TEMSYS_ENABLE_SAFETY_CHECKS` is enabled.

## Core Functions

* Lifecycle: `flt_ema_init`, `flt_ema_deinit`, `flt_ema_create`, `flt_ema_destroy`, `flt_ema_reset`
* Execution: `flt_ema_process`, `flt_ema_process_scalar`
* State: `flt_ema_set_state`, `flt_ema_get_average`
* Faults: `flt_ema_get_fault_flags`, `flt_ema_clear_fault_flags`

## Minimal Example

```c
#include "flt_ema.h"

static flt_ema_storage_t storage;
static temsys_real_t buf[FLT_EMA_BUFFER_SIZE(1)];
flt_ema_config_t cfg = FLT_EMA_CONFIG_DEFAULT(1u, 0.2f, buf);
flt_ema_handle_t flt = NULL;
if (flt_ema_init(&storage, &cfg, &flt) == TEMSYS_OK) {
    temsys_real_t y = 0.0f;
    flt_ema_process_scalar(flt, 10.0f, &y);
    flt_ema_deinit(flt);
}
```
