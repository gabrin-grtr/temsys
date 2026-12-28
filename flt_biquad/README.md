# `flt_biquad`

## Summary

N-dimensional cascaded second-order sections IIR filter.

## Mathematical Model

$$
H(z) = \frac{b_0 + b_1 z^{-1} + b_2 z^{-2}}{1 + a_1 z^{-1} + a_2 z^{-2}}
$$

## Storage

* Instance: `flt_biquad_storage_t`
* Working buffer: `FLT_BIQUAD_BUFFER_SIZE(dim, num_sections)` elements of `temsys_real_t`

## Parameters

Unit symbols follow [Units and Conventions](../docs/user/units.md).

| Field | Unit | Domain | Default |
| :--- | :--- | :--- | :--- |
| `dim` | channels | `> 0` | required |
| `num_sections` | stages | `> 0` | required |
| `sections` | dimensionless | normalized `b0`, `b1`, `b2`, `a1`, `a2` coefficients (`a0` = `1`) | required |

## Constraints

* Coefficients must be computed externally.
* Uses a first-order update when `b2` and `a2` are `0` for all sections.

## Core Functions

* Lifecycle: `flt_biquad_init`, `flt_biquad_deinit`, `flt_biquad_reset`
* Execution: `flt_biquad_process`, `flt_biquad_process_scalar`
* Faults: `flt_biquad_get_fault_flags`, `flt_biquad_clear_fault_flags`

## Minimal Example

```c
#include "flt_biquad.h"

static flt_biquad_storage_t storage;
static temsys_real_t buf[FLT_BIQUAD_BUFFER_SIZE(1, 1)];
const flt_biquad_section_t sec[1] = {{ 0.2f, 0.0f, 0.0f, -0.8f, 0.0f }};
flt_biquad_config_t cfg = { .dim = 1u, .num_sections = 1u, .sections = sec, .memory_buffer = buf };
flt_biquad_handle_t flt = NULL;
if (flt_biquad_init(&storage, &cfg, &flt) == TEMSYS_OK) {
    temsys_real_t y = 0.0f;
    flt_biquad_process_scalar(flt, 1.0f, &y);
    flt_biquad_deinit(flt);
}
```
