/**
 * @file obs_ekf.c
 * @brief Square-root Extended Kalman Filter implementation.
 */

#include "obs_ekf.h"
#include "temsys_port.h"
#include <string.h>

#if TEMSYS_ENABLE_DYNAMIC_ALLOC
#include <stdlib.h>
#endif

static void obs_ekf_reset_state(struct obs_ekf_t *dev)
{
    memset(dev->x, 0, sizeof(dev->x));
    memset(dev->s, 0, sizeof(dev->s));
    for (size_t i = 0u; i < dev->dim; ++i) {
        dev->s[i][i] = dev->init_std[i];
    }
}

static temsys_status_t obs_ekf_setup(struct obs_ekf_t *dev, const obs_ekf_config_t *config)
{
    if (config->dim == 0u || config->dim > OBS_EKF_MAX_DIM || config->predict_fn == NULL ||
        !TEMSYS_ISFINITE(config->gate_sigma)) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    for (size_t i = 0u; i < config->dim; ++i) {
        const temsys_real_t qv = (config->process_noise_std != NULL)
                                     ? config->process_noise_std[i]
                                     : config->process_noise_std_scalar;
        const temsys_real_t sv_raw = (config->initial_std != NULL)
                                         ? config->initial_std[i]
                                         : config->initial_std_scalar;
        if (!TEMSYS_ISFINITE(qv) || qv < (temsys_real_t)0.0 ||
            !TEMSYS_ISFINITE(sv_raw) || sv_raw < (temsys_real_t)0.0) {
            return TEMSYS_ERR_INVALID_ARG;
        }
        dev->q_std[i] = qv;
        dev->init_std[i] = (sv_raw > (temsys_real_t)0.0) ? sv_raw : (temsys_real_t)1.0;
    }

    dev->dim = config->dim;
    dev->predict_fn = config->predict_fn;
    dev->user_ctx = config->user_ctx;
    dev->gate_sigma_sq = (config->gate_sigma > (temsys_real_t)0.0)
                             ? (config->gate_sigma * config->gate_sigma)
                             : (temsys_real_t)0.0;
    obs_ekf_reset_state(dev);
    dev->fault_flags = TEMSYS_FAULT_NONE;
    dev->is_initialized = true;
    return TEMSYS_OK;
}

/* Overflow-safe scaled Givens rotation zeroing row_b[k] against row_a[k] with non-negative pivot. */
static void givens_zero_entry(size_t n, size_t k, temsys_real_t *row_a, temsys_real_t *row_b)
{
    const temsys_real_t b = row_b[k];
    const temsys_real_t abs_b = TEMSYS_FABS(b);
    if (abs_b <= (temsys_real_t)0.0) {
        return;
    }

    const temsys_real_t a = row_a[k];
    const temsys_real_t abs_a = TEMSYS_FABS(a);
    temsys_real_t c;
    temsys_real_t s;
    temsys_real_t hyp;

    if (abs_a >= abs_b) {
        const temsys_real_t t = b / a;
        const temsys_real_t u = TEMSYS_SQRT((temsys_real_t)1.0 + (t * t));
        hyp = abs_a * u;
        c = ((a >= (temsys_real_t)0.0) ? (temsys_real_t)1.0 : (temsys_real_t)-1.0) / u;
        s = c * t;
    } else {
        const temsys_real_t t = a / b;
        const temsys_real_t u = TEMSYS_SQRT((temsys_real_t)1.0 + (t * t));
        hyp = abs_b * u;
        s = ((b >= (temsys_real_t)0.0) ? (temsys_real_t)1.0 : (temsys_real_t)-1.0) / u;
        c = s * t;
    }

    row_a[k] = hyp;
    row_b[k] = (temsys_real_t)0.0;
    for (size_t j = k + 1u; j < n; ++j) {
        const temsys_real_t aj = row_a[j];
        const temsys_real_t bj = row_b[j];
        row_a[j] = (c * aj) + (s * bj);
        row_b[j] = (-s * aj) + (c * bj);
    }
}

/* Replace mat (F) in-place with (F * S)^T. */
static void obs_ekf_mul_fs_transpose(const struct obs_ekf_t *ekf,
                                     size_t n,
                                     temsys_real_t *mat)
{
    temsys_real_t row[OBS_EKF_MAX_DIM] = { (temsys_real_t)0.0 };
    for (size_t i = 0u; i < n; ++i) {
        for (size_t j = 0u; j < n; ++j) {
            temsys_real_t sum = (temsys_real_t)0.0;
            for (size_t k = 0u; k < n; ++k) {
                sum += mat[(i * n) + k] * ekf->s[k][j];
            }
            row[j] = sum;
        }
        for (size_t j = 0u; j < n; ++j) {
            mat[(i * n) + j] = row[j];
        }
    }

    for (size_t i = 0u; i < n; ++i) {
        for (size_t j = i + 1u; j < n; ++j) {
            const temsys_real_t tmp = mat[(i * n) + j];
            mat[(i * n) + j] = mat[(j * n) + i];
            mat[(j * n) + i] = tmp;
        }
    }
}

/* Compute upper-triangular R (n x n) in-place via scaled Givens rotations and fold diag(q_std * sqrt(dt)). */
static bool obs_ekf_qr_factor(size_t n,
                              temsys_real_t *mat,
                              const temsys_real_t *q_std,
                              temsys_real_t sqrt_dt)
{
    temsys_real_t row[OBS_EKF_MAX_DIM] = { (temsys_real_t)0.0 };

    for (size_t k = 0u; k < n; ++k) {
        for (size_t i = k + 1u; i < n; ++i) {
            givens_zero_entry(n, k, &mat[k * n], &mat[i * n]);
        }
        if (mat[(k * n) + k] < (temsys_real_t)0.0) {
            for (size_t j = k; j < n; ++j) {
                mat[(k * n) + j] = -mat[(k * n) + j];
            }
        }
    }

    for (size_t r = 0u; r < n; ++r) {
        const temsys_real_t qr = q_std[r] * sqrt_dt;
        if (qr <= (temsys_real_t)0.0) {
            continue;
        }
        memset(row, 0, sizeof(row));
        row[r] = qr;
        for (size_t k = r; k < n; ++k) {
            givens_zero_entry(n, k, &mat[k * n], row);
        }
    }

    /* Verify both R and P = R^T * R remain finite in temsys_real_t before committing. */
    for (size_t i = 0u; i < n; ++i) {
        temsys_real_t col_sq = (temsys_real_t)0.0;
        for (size_t j = 0u; j <= i; ++j) {
            const temsys_real_t rij = mat[(j * n) + i];
            if (!TEMSYS_ISFINITE(rij)) {
                return false;
            }
            col_sq += rij * rij;
        }
        if (!TEMSYS_ISFINITE(col_sq)) {
            return false;
        }
    }
    return true;
}

static bool obs_ekf_all_finite(const temsys_real_t *vals, size_t count)
{
    for (size_t i = 0u; i < count; ++i) {
        if (!TEMSYS_ISFINITE(vals[i])) {
            return false;
        }
    }
    return true;
}

static temsys_status_t obs_ekf_flag_non_finite(struct obs_ekf_t *ekf)
{
    ekf->fault_flags |= TEMSYS_FAULT_NON_FINITE_INPUT;
    temsys_port_notify_fault("obs_ekf", ekf->fault_flags);
    return TEMSYS_ERR_NON_FINITE;
}

temsys_status_t obs_ekf_init(obs_ekf_storage_t *storage,
                             const obs_ekf_config_t *config,
                             obs_ekf_handle_t *ret_ekf)
{
    if (storage == NULL || config == NULL || ret_ekf == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    memset(storage, 0, sizeof(*storage));
    struct obs_ekf_t *dev = storage;
    dev->owns_struct = false;

    const temsys_status_t status = obs_ekf_setup(dev, config);
    if (status != TEMSYS_OK) {
        memset(storage, 0, sizeof(*storage));
        return status;
    }

    *ret_ekf = dev;
    return TEMSYS_OK;
}

temsys_status_t obs_ekf_deinit(obs_ekf_handle_t ekf)
{
    if (ekf == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!ekf->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    ekf->is_initialized = false;
    return TEMSYS_OK;
}

#if TEMSYS_ENABLE_DYNAMIC_ALLOC
temsys_status_t obs_ekf_create(const obs_ekf_config_t *config, obs_ekf_handle_t *ret_ekf)
{
    if (config == NULL || ret_ekf == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    struct obs_ekf_t *dev = (struct obs_ekf_t *)calloc(1u, sizeof(struct obs_ekf_t));
    if (dev == NULL) {
        return TEMSYS_ERR_NO_MEM;
    }

    dev->owns_struct = true;
    const temsys_status_t status = obs_ekf_setup(dev, config);
    if (status != TEMSYS_OK) {
        free(dev);
        return status;
    }

    *ret_ekf = dev;
    return TEMSYS_OK;
}

temsys_status_t obs_ekf_destroy(obs_ekf_handle_t ekf)
{
    if (ekf == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!ekf->owns_struct) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    ekf->is_initialized = false;
    free(ekf);
    return TEMSYS_OK;
}
#endif

temsys_status_t obs_ekf_reset(obs_ekf_handle_t ekf)
{
    if (ekf == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!ekf->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    obs_ekf_reset_state(ekf);
    ekf->fault_flags = TEMSYS_FAULT_NONE;
    return TEMSYS_OK;
}

temsys_status_t obs_ekf_set_state(obs_ekf_handle_t ekf, const temsys_real_t *state)
{
    if (ekf == NULL || state == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!ekf->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
#if TEMSYS_ENABLE_SAFETY_CHECKS
    if (!obs_ekf_all_finite(state, ekf->dim)) {
        return obs_ekf_flag_non_finite(ekf);
    }
#endif
    for (size_t i = 0u; i < ekf->dim; ++i) {
        ekf->x[i] = state[i];
    }
    return TEMSYS_OK;
}

temsys_status_t obs_ekf_get_state(obs_ekf_handle_t ekf, temsys_real_t *out_state)
{
    if (ekf == NULL || out_state == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!ekf->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    for (size_t i = 0u; i < ekf->dim; ++i) {
        out_state[i] = ekf->x[i];
    }
    return TEMSYS_OK;
}

temsys_status_t obs_ekf_get_covariance(obs_ekf_handle_t ekf, temsys_real_t *out_p_row_major)
{
    if (ekf == NULL || out_p_row_major == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!ekf->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    const size_t n = ekf->dim;
    for (size_t i = 0u; i < n; ++i) {
        for (size_t j = 0u; j < n; ++j) {
            temsys_real_t sum = (temsys_real_t)0.0;
            for (size_t k = 0u; k < n; ++k) {
                sum += ekf->s[i][k] * ekf->s[j][k];
            }
            out_p_row_major[(i * n) + j] = sum;
        }
    }
    return TEMSYS_OK;
}

#if TEMSYS_ENABLE_DIAGNOSTICS
temsys_status_t obs_ekf_get_sqrt_covariance(obs_ekf_handle_t ekf, temsys_real_t *out_s_row_major)
{
    if (ekf == NULL || out_s_row_major == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!ekf->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    const size_t n = ekf->dim;
    for (size_t i = 0u; i < n; ++i) {
        for (size_t j = 0u; j < n; ++j) {
            out_s_row_major[(i * n) + j] = ekf->s[i][j];
        }
    }
    return TEMSYS_OK;
}
#endif

temsys_status_t obs_ekf_get_fault_flags(obs_ekf_handle_t ekf, temsys_fault_flags_t *out_flags)
{
    if (ekf == NULL || out_flags == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!ekf->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    *out_flags = ekf->fault_flags;
    return TEMSYS_OK;
}

temsys_status_t obs_ekf_clear_fault_flags(obs_ekf_handle_t ekf)
{
    if (ekf == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!ekf->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    ekf->fault_flags = TEMSYS_FAULT_NONE;
    return TEMSYS_OK;
}

temsys_status_t obs_ekf_predict(obs_ekf_handle_t ekf,
                                const temsys_real_t *control_u,
                                temsys_real_t dt_s)
{
    if (ekf == NULL || !TEMSYS_ISFINITE(dt_s) || dt_s <= (temsys_real_t)0.0) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!ekf->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    const size_t n = ekf->dim;
    temsys_real_t x_next[OBS_EKF_MAX_DIM] = { (temsys_real_t)0.0 };
    temsys_real_t *mat = ekf->work;
    memset(mat, 0, sizeof(ekf->work));

    const temsys_status_t cb_st = ekf->predict_fn(ekf->x, control_u, dt_s, x_next, mat, ekf->user_ctx);
    if (cb_st != TEMSYS_OK) {
        return cb_st;
    }

#if TEMSYS_ENABLE_SAFETY_CHECKS
    if (!obs_ekf_all_finite(x_next, n) || !obs_ekf_all_finite(mat, n * n)) {
        return obs_ekf_flag_non_finite(ekf);
    }
#endif

    obs_ekf_mul_fs_transpose(ekf, n, mat);

    if (!obs_ekf_qr_factor(n, mat, ekf->q_std, TEMSYS_SQRT(dt_s))) {
        return obs_ekf_flag_non_finite(ekf);
    }

    for (size_t i = 0u; i < n; ++i) {
        ekf->x[i] = x_next[i];
        for (size_t j = 0u; j < n; ++j) {
            /* S_new = R^T (lower triangular). */
            ekf->s[i][j] = (j <= i) ? mat[(j * n) + i] : (temsys_real_t)0.0;
        }
    }
    return TEMSYS_OK;
}

static bool obs_ekf_potter_stage_commit(struct obs_ekf_t *ekf,
                                        temsys_real_t k_nu,
                                        temsys_real_t gamma,
                                        const temsys_real_t *sv,
                                        const temsys_real_t *v)
{
    const size_t n = (ekf->dim <= OBS_EKF_MAX_DIM) ? ekf->dim : OBS_EKF_MAX_DIM;
    temsys_real_t x_next[OBS_EKF_MAX_DIM] = { (temsys_real_t)0.0 };

    for (size_t i = 0u; i < n; ++i) {
        const temsys_real_t xi = ekf->x[i] + (k_nu * sv[i]);
        if (!TEMSYS_ISFINITE(xi)) {
            return false;
        }
        x_next[i] = xi;
    }

    for (size_t i = 0u; i < n; ++i) {
        temsys_real_t row_sq = (temsys_real_t)0.0;
        for (size_t j = 0u; j < n; ++j) {
            const temsys_real_t sij = ekf->s[i][j] - ((gamma * sv[i]) * v[j]);
            if (!TEMSYS_ISFINITE(sij)) {
                return false;
            }
            ekf->work[(i * n) + j] = sij;
            row_sq += sij * sij;
        }
        if (!TEMSYS_ISFINITE(row_sq)) {
            return false;
        }
    }

    for (size_t i = 0u; i < n; ++i) {
        ekf->x[i] = x_next[i];
        for (size_t j = 0u; j < n; ++j) {
            ekf->s[i][j] = ekf->work[(i * n) + j];
        }
    }
    return true;
}

static temsys_status_t obs_ekf_potter_update(struct obs_ekf_t *ekf,
                                             temsys_real_t nu,
                                             const temsys_real_t *h_row,
                                             temsys_real_t meas_std_r)
{
    const size_t n = (ekf->dim <= OBS_EKF_MAX_DIM) ? ekf->dim : OBS_EKF_MAX_DIM;
    temsys_real_t v[OBS_EKF_MAX_DIM] = { (temsys_real_t)0.0 };
    temsys_real_t scale = meas_std_r;

    /* v = S^T * H^T, scaled by max(|v|, r) to prevent squaring overflow. */
    for (size_t j = 0u; j < n; ++j) {
        temsys_real_t sum = (temsys_real_t)0.0;
        for (size_t i = 0u; i < n; ++i) {
            sum += ekf->s[i][j] * h_row[i];
        }
        v[j] = sum;
        const temsys_real_t abs_v = TEMSYS_FABS(sum);
        if (abs_v > scale) {
            scale = abs_v;
        }
    }

    if (!TEMSYS_ISFINITE(scale)) {
        return obs_ekf_flag_non_finite(ekf);
    }
    if (scale <= (temsys_real_t)1e-15) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    const temsys_real_t inv_scale = (temsys_real_t)1.0 / scale;
    const temsys_real_t r_s = meas_std_r * inv_scale;
    temsys_real_t s_scaled = r_s * r_s;
    for (size_t j = 0u; j < n; ++j) {
        v[j] *= inv_scale;
        s_scaled += v[j] * v[j];
    }

    const temsys_real_t nu_s = nu * inv_scale;
    if (ekf->gate_sigma_sq > (temsys_real_t)0.0 &&
        (nu_s * nu_s) > (ekf->gate_sigma_sq * s_scaled)) {
        ekf->fault_flags |= TEMSYS_FAULT_OUT_OF_RANGE;
        temsys_port_notify_fault("obs_ekf", ekf->fault_flags);
        return TEMSYS_ERR_FAULT_ACTIVE;
    }

    /* sv = S * v_scaled */
    temsys_real_t sv[OBS_EKF_MAX_DIM] = { (temsys_real_t)0.0 };
    for (size_t i = 0u; i < n; ++i) {
        temsys_real_t sum = (temsys_real_t)0.0;
        for (size_t j = 0u; j < n; ++j) {
            sum += ekf->s[i][j] * v[j];
        }
        sv[i] = sum;
    }

    const temsys_real_t inv_s = (temsys_real_t)1.0 / s_scaled;
    const temsys_real_t gamma = (temsys_real_t)1.0 / (s_scaled + (r_s * TEMSYS_SQRT(s_scaled)));
    const temsys_real_t k_nu = inv_s * nu_s;

    if (!TEMSYS_ISFINITE(k_nu) || !TEMSYS_ISFINITE(gamma) || !obs_ekf_all_finite(sv, n) ||
        !obs_ekf_potter_stage_commit(ekf, k_nu, gamma, sv, v)) {
        return obs_ekf_flag_non_finite(ekf);
    }

    return TEMSYS_OK;
}

temsys_status_t obs_ekf_update_scalar(obs_ekf_handle_t ekf,
                                      temsys_real_t measurement,
                                      temsys_real_t meas_std_r,
                                      obs_ekf_meas_fn_t meas_fn,
                                      void *user_ctx)
{
    if (ekf == NULL || meas_fn == NULL ||
        !TEMSYS_ISFINITE(meas_std_r) || meas_std_r <= (temsys_real_t)0.0) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!ekf->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

#if TEMSYS_ENABLE_SAFETY_CHECKS
    if (!TEMSYS_ISFINITE(measurement)) {
        return obs_ekf_flag_non_finite(ekf);
    }
#endif

    temsys_real_t h_pred = (temsys_real_t)0.0;
    temsys_real_t h_row[OBS_EKF_MAX_DIM] = { (temsys_real_t)0.0 };

    const temsys_status_t cb_st = meas_fn(ekf->x, &h_pred, h_row, user_ctx);
    if (cb_st != TEMSYS_OK) {
        return cb_st;
    }

#if TEMSYS_ENABLE_SAFETY_CHECKS
    if (!TEMSYS_ISFINITE(h_pred) || !obs_ekf_all_finite(h_row, ekf->dim)) {
        return obs_ekf_flag_non_finite(ekf);
    }
#endif

    return obs_ekf_potter_update(ekf, measurement - h_pred, h_row, meas_std_r);
}
