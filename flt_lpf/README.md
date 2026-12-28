# `flt_lpf`

## Summary

N-dimensional first-order low-pass IIR filter.

## Mathematical Model

$$
y[k] = \alpha u[k] + (1 - \alpha) y[k-1]
$$

$$
\alpha = \frac{2 \pi f_c \Delta t}{1 + 2 \pi f_c \Delta t}
$$

## Storage

* Instance: `flt_lpf_storage_t`
* Working buffer: `FLT_LPF_BUFFER_SIZE(dim)` elements of `temsys_real_t`

## Parameters

Unit symbols follow [Units and Conventions](../docs/user/units.md).

| Field | Unit | Domain | Default |
| :--- | :--- | :--- | :--- |
| `dim` | channels | `> 0` | required |
| `mode` | enum | `DIRECT` or `CUTOFF` | `FLT_LPF_INIT_DIRECT` |
| `alpha` | dimensionless | `(0, 1]` | required in `DIRECT` |
| `cutoff_freq_hz` | Hz | `> 0` | required in `CUTOFF` |
| `sample_period_s` | s | `> 0` | required in `CUTOFF` |

## Constraints

* Rejects non-finite samples without modifying state when `TEMSYS_ENABLE_SAFETY_CHECKS` is enabled.

## Core Functions

* Lifecycle: `flt_lpf_init`, `flt_lpf_deinit`, `flt_lpf_create`, `flt_lpf_destroy`, `flt_lpf_reset`
* Execution: `flt_lpf_process`, `flt_lpf_process_scalar`
* State: `flt_lpf_set_state`, `flt_lpf_get_output`
* Faults: `flt_lpf_get_fault_flags`, `flt_lpf_clear_fault_flags`

## Minimal Example

```c
#include "flt_lpf.h"

static flt_lpf_storage_t storage;
static temsys_real_t buf[FLT_LPF_BUFFER_SIZE(1)];
flt_lpf_config_t cfg = FLT_LPF_CONFIG_CUTOFF(1u, 10.0f, 0.01f, buf);
flt_lpf_handle_t flt = NULL;
if (flt_lpf_init(&storage, &cfg, &flt) == TEMSYS_OK) {
    temsys_real_t y = 0.0f;
    flt_lpf_process_scalar(flt, 1.0f, &y);
    flt_lpf_deinit(flt);
}
```
