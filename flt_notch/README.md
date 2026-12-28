# `flt_notch`

## Summary

N-dimensional biquad notch filter parameterized by center frequency and quality factor.

## Storage

* Instance: `flt_notch_storage_t`
* Working buffer: `FLT_NOTCH_BUFFER_SIZE(dim)` elements of `temsys_real_t`

## Parameters

Unit symbols follow [Units and Conventions](../docs/user/units.md).

| Field | Unit | Domain | Default |
| :--- | :--- | :--- | :--- |
| `dim` | channels | `> 0` | required |
| `sample_rate_hz` | Hz | `> 0` | required |
| `center_freq_hz` | Hz | `(0, sample_rate_hz / 2)` | required |
| `q_factor` | dimensionless | `> 0` | required |

## Constraints

* Rejects non-finite inputs without modifying state when `TEMSYS_ENABLE_SAFETY_CHECKS` is enabled.

## Core Functions

* Lifecycle: `flt_notch_init`, `flt_notch_deinit`, `flt_notch_reset`
* Tuning: `flt_notch_set_frequency`
* Execution: `flt_notch_process`, `flt_notch_process_scalar`
* Faults: `flt_notch_get_fault_flags`, `flt_notch_clear_fault_flags`

## Minimal Example

```c
#include "flt_notch.h"

static flt_notch_storage_t storage;
static temsys_real_t buf[FLT_NOTCH_BUFFER_SIZE(1)];
flt_notch_config_t cfg = { .dim = 1u, .sample_rate_hz = 1000.0f, .center_freq_hz = 60.0f, .q_factor = 10.0f, .memory_buffer = buf };
flt_notch_handle_t flt = NULL;
if (flt_notch_init(&storage, &cfg, &flt) == TEMSYS_OK) {
    temsys_real_t y = 0.0f;
    flt_notch_process_scalar(flt, 1.0f, &y);
    flt_notch_deinit(flt);
}
```
