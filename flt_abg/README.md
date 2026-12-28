# `flt_abg`

## Summary

N-dimensional alpha-beta-gamma kinematic tracking filter.

## Mathematical Model

$$
x_{\text{pred}} = x[k-1] + \Delta t v[k-1] + 0.5 \Delta t^2 a[k-1]
$$

$$
v_{\text{pred}} = v[k-1] + \Delta t a[k-1], \qquad r = z[k] - x_{\text{pred}}
$$

$$
x[k] = x_{\text{pred}} + \alpha r, \qquad v[k] = v_{\text{pred}} + \frac{\beta}{\Delta t} r, \qquad a[k] = a[k-1] + \frac{2 \gamma}{\Delta t^2} r
$$

In `STATISTICAL` mode, the tracking index is $\lambda = \Delta t^2 \cdot \mathrm{maneuverability} / \mathrm{measurement\_noise}$, which is dimensionless when `maneuverability` is in `meas²/s²` and `measurement_noise` is in `meas²`.

## Storage

* Instance: `flt_abg_storage_t`
* Working buffer: `FLT_ABG_BUFFER_SIZE(dim)` elements of `temsys_real_t`

## Parameters

Unit symbols follow [Units and Conventions](../docs/user/units.md).

| Field | Unit | Domain | Default |
| :--- | :--- | :--- | :--- |
| `dim` | channels | `> 0` | required |
| `mode` | enum | `DIRECT` or `STATISTICAL` | `FLT_ABG_INIT_DIRECT` |
| `sample_period_s` | s | `> 0` | required |
| `direct.alpha`, `beta`, `gamma` | dimensionless | `0 < a < 1`, `b, g > 0`, `2a + b + 0.5g < 4` | required in `DIRECT` |
| `statistical.maneuverability` | meas²/s² | `> 0` | required in `STATISTICAL` |
| `statistical.measurement_noise` | meas² | `> 0` | required in `STATISTICAL` |

## Constraints

* Assumes a constant sampling period across steps.
* Diagnostic coefficient getter requires `TEMSYS_ENABLE_DIAGNOSTICS`.

## Core Functions

* Lifecycle: `flt_abg_init`, `flt_abg_deinit`, `flt_abg_create`, `flt_abg_destroy`, `flt_abg_reset`
* Execution: `flt_abg_process`, `flt_abg_process_scalar`
* State: `flt_abg_set_state`, `flt_abg_set_state_scalar`, `flt_abg_get_state`, `flt_abg_get_state_scalar`
* Diagnostics: `flt_abg_get_coefficients`
* Faults: `flt_abg_get_fault_flags`, `flt_abg_clear_fault_flags`

## Minimal Example

```c
#include "flt_abg.h"

static flt_abg_storage_t storage;
static temsys_real_t buf[FLT_ABG_BUFFER_SIZE(1)];
flt_abg_config_t cfg = FLT_ABG_CONFIG_DEFAULT(1u, 0.01f, 0.4f, 0.1f, 0.01f, buf);
flt_abg_handle_t flt = NULL;
if (flt_abg_init(&storage, &cfg, &flt) == TEMSYS_OK) {
    flt_abg_output_scalar_t out = {0};
    flt_abg_process_scalar(flt, 1.25f, &out);
    flt_abg_deinit(flt);
}
```
