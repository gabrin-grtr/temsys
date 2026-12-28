# `obs_ekf`

## Summary

Square-root Extended Kalman Filter for nonlinear state estimation up to six states.

## Mathematical Model

The filter stores the Cholesky factor $S$ of the error covariance $P = S S^\top$ and propagates it via Householder QR factorization of the $2n \times n$ compound matrix:

$$
A = \begin{bmatrix} (F S)^\top \\ \operatorname{diag}(q_{\text{std}} \sqrt{\Delta t}) \end{bmatrix}, \quad A = Q R \implies S_{k \mid k-1} = R^\top
$$

Each scalar measurement $z = h(x) + v$ with standard deviation $r$ applies Potter's square-root update:

$$
f = S^\top H^\top, \quad s = f^\top f + r^2, \quad \alpha = \frac{1}{s + r \sqrt{s}}
$$

$$
K = \frac{S f}{s}, \quad x^+ = x + K (z - h(x)), \quad S^+ = S - \alpha (S f) f^\top
$$

## Storage

* Instance: `obs_ekf_storage_t`

## Parameters

Unit symbols follow [Units and Conventions](../docs/user/units.md).

| Field | Unit | Domain | Default |
| :--- | :--- | :--- | :--- |
| `dim` | — | `1` to `OBS_EKF_MAX_DIM` (`6`) | required |
| `predict_fn` | — | state transition and Jacobian callback | required |
| `user_ctx` | — | optional context pointer for `predict_fn` | `NULL` |
| `process_noise_std` | state / s^(1/2) | optional per-state array of length `dim`, `>= 0` | `NULL` |
| `process_noise_std_scalar` | state / s^(1/2) | `>= 0`; used when `process_noise_std` is `NULL` | `0.0` |
| `initial_std` | state | optional per-state initial std dev array of length `dim`, `>= 0` | `NULL` |
| `initial_std_scalar` | state | `>= 0`; used when `initial_std` is `NULL` | `0` selects `1.0` |
| `gate_sigma` | dimensionless | innovation std dev; `<= 0` disables gating | disabled |

## Constraints

* Maximum state dimension is fixed at `OBS_EKF_MAX_DIM` (`6`).
* Multi-component vector measurements are fused sequentially by calling `obs_ekf_update_scalar` once per independent scalar channel.
* Measurements rejected by innovation gating return `TEMSYS_ERR_FAULT_ACTIVE` and set `TEMSYS_FAULT_OUT_OF_RANGE` without mutating state.
* `obs_ekf_get_sqrt_covariance` is compiled only when `TEMSYS_ENABLE_DIAGNOSTICS` is `1`.

## Core Functions

* Lifecycle: `obs_ekf_init`, `obs_ekf_deinit`, `obs_ekf_reset`
* Dynamic allocation: `obs_ekf_create`, `obs_ekf_destroy` (when `TEMSYS_ENABLE_DYNAMIC_ALLOC` is `1`)
* Estimation: `obs_ekf_predict`, `obs_ekf_update_scalar`
* State access: `obs_ekf_set_state`, `obs_ekf_get_state`, `obs_ekf_get_covariance`, `obs_ekf_get_sqrt_covariance`
* Faults: `obs_ekf_get_fault_flags`, `obs_ekf_clear_fault_flags`

## Minimal Example

```c
#include "obs_ekf.h"

static temsys_status_t predict_cv(const temsys_real_t *x, const temsys_real_t *u, temsys_real_t dt_s,
                                  temsys_real_t *x_next, temsys_real_t *f, void *ctx)
{
    (void)u;
    (void)ctx;
    x_next[0] = x[0] + (x[1] * dt_s);
    x_next[1] = x[1];
    f[0] = (temsys_real_t)1.0; f[1] = dt_s;
    f[2] = (temsys_real_t)0.0; f[3] = (temsys_real_t)1.0;
    return TEMSYS_OK;
}

static temsys_status_t meas_range(const temsys_real_t *x, temsys_real_t *h, temsys_real_t *h_row, void *ctx)
{
    (void)ctx;
    const temsys_real_t d = (temsys_real_t)5.0;
    const temsys_real_t r = TEMSYS_SQRT((x[0] * x[0]) + (d * d));
    *h = r;
    h_row[0] = x[0] / r;
    h_row[1] = (temsys_real_t)0.0;
    return TEMSYS_OK;
}

static obs_ekf_storage_t storage;

void run_example(void)
{
    obs_ekf_config_t cfg = {
        .dim = 2u,
        .predict_fn = predict_cv,
        .process_noise_std_scalar = (temsys_real_t)0.05,
        .initial_std_scalar = (temsys_real_t)2.0,
        .gate_sigma = (temsys_real_t)4.0
    };
    obs_ekf_handle_t ekf = NULL;
    if (obs_ekf_init(&storage, &cfg, &ekf) == TEMSYS_OK) {
        obs_ekf_predict(ekf, NULL, (temsys_real_t)0.02);
        obs_ekf_update_scalar(ekf, (temsys_real_t)5.2, (temsys_real_t)0.05, meas_range, NULL);
        obs_ekf_deinit(ekf);
    }
}
```
