# `flt_median`

## Summary

N-dimensional fixed-window median filter.

## Storage

* Instance: `flt_median_storage_t`
* Working buffer: `FLT_MEDIAN_BUFFER_SIZE(dim, window_size)` elements of `temsys_real_t`

## Parameters

Unit symbols follow [Units and Conventions](../docs/user/units.md).

| Field | Unit | Domain | Default |
| :--- | :--- | :--- | :--- |
| `dim` | channels | `> 0` | required |
| `window_size` | samples | odd integer `>= 3` | required |

## Constraints

* Rejects non-finite inputs without modifying the ring buffer when `TEMSYS_ENABLE_SAFETY_CHECKS` is enabled.

## Core Functions

* Lifecycle: `flt_median_init`, `flt_median_deinit`, `flt_median_reset`
* Execution: `flt_median_process`, `flt_median_process_scalar`
* Faults: `flt_median_get_fault_flags`, `flt_median_clear_fault_flags`

## Minimal Example

```c
#include "flt_median.h"

static flt_median_storage_t storage;
static temsys_real_t buf[FLT_MEDIAN_BUFFER_SIZE(1, 5)];
flt_median_config_t cfg = { .dim = 1u, .window_size = 5u, .memory_buffer = buf };
flt_median_handle_t flt = NULL;
if (flt_median_init(&storage, &cfg, &flt) == TEMSYS_OK) {
    temsys_real_t y = 0.0f;
    flt_median_process_scalar(flt, 10.0f, &y);
    flt_median_deinit(flt);
}
```
