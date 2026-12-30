# `obs_kalman`

## Summary

Linear Kalman observer for 1D, constant-velocity, and constant-acceleration models.

## Storage

* Instance: `obs_kalman_storage_t`
* Optional delayed-update history buffer: `temsys_real_t[OBS_KALMAN_HISTORY_BUFFER_SIZE(history_len)]` (element count)

## Parameters

Unit symbols follow [Units and Conventions](../docs/user/units.md).

| Field | Unit | Domain | Default |
| :--- | :--- | :--- | :--- |
| `model` | — | `1D`, `CV`, or `CA` | required |
| `process_noise` | meas²/s (1D), meas²/s³ (CV), meas²/s⁵ (CA) | `>= 0` | required |
| `initial_cov` | meas² | `>= 0`; shared across `P` diagonal in `CV`/`CA` | `0` selects `1.0` |
| `gate_sigma` | dimensionless | innovation std dev; `<= 0` disables gating | disabled |
| `history_len` | samples | circular history capacity in recorded steps; `0` disables delayed updates | `0` |
| `history_buffer` | — | caller-owned array of `OBS_KALMAN_HISTORY_BUFFER_SIZE(history_len)` elements; required when `history_len > 0` | `NULL` |

## Constraints

* Supports fixed linear state orders of 1, 2, and 3 only.
* Measurements rejected by innovation gating return `TEMSYS_ERR_FAULT_ACTIVE` and set `TEMSYS_FAULT_OUT_OF_RANGE`.
* Delayed measurements via `obs_kalman_update_delayed` require `history_len > 0` when `delay_s > 0`; delays exceeding the buffered time span return `TEMSYS_ERR_FAULT_ACTIVE` and set `TEMSYS_FAULT_OUT_OF_RANGE`.

## Core Functions

* Lifecycle: `obs_kalman_init`, `obs_kalman_deinit`, `obs_kalman_reset`
* Estimation: `obs_kalman_predict`, `obs_kalman_update`, `obs_kalman_update_state`, `obs_kalman_update_delayed`
* State access: `obs_kalman_set_state`, `obs_kalman_get_state`, `obs_kalman_get_covariance`
* Faults: `obs_kalman_get_fault_flags`, `obs_kalman_clear_fault_flags`

## Minimal Example

```c
#include "obs_kalman.h"

static obs_kalman_storage_t storage;
obs_kalman_config_t cfg = { .model = OBS_KALMAN_MODEL_CV, .process_noise = 0.1f, .initial_cov = 10.0f, .gate_sigma = 4.0f };
obs_kalman_handle_t obs = NULL;
if (obs_kalman_init(&storage, &cfg, &obs) == TEMSYS_OK) {
    obs_kalman_predict(obs, 0.01f);
    obs_kalman_update(obs, 1.0f, 0.05f);
    obs_kalman_deinit(obs);
}
```
