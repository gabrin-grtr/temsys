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

/* Compute upper-triangular R (n x n) via Householder reflections on A (m x n), m = 2*n. */
static void householder_qr(size_t m, size_t n,
                           temsys_real_t a[2u * OBS_EKF_MAX_DIM][OBS_EKF_MAX_DIM])
{
    for (size_t k = 0u; k < n; ++k) {
        temsys_real_t norm_sq = (temsys_real_t)0.0;
        for (size_t i = k; i < m; ++i) {
            norm_sq += a[i][k] * a[i][k];
        }
        const temsys_real_t norm = TEMSYS_SQRT(norm_sq);
        if (norm <= (temsys_real_t)1e-15) {
            continue;
        }

        const temsys_real_t sign = (a[k][k] >= (temsys_real_t)0.0) ? (temsys_real_t)1.0 : (temsys_real_t)-1.0;
        const temsys_real_t u0 = a[k][k] + (sign * norm);
        temsys_real_t v_norm_sq = u0 * u0;
        for (size_t i = k + 1u; i < m; ++i) {
            v_norm_sq += a[i][k] * a[i][k];
        }
        if (v_norm_sq <= (temsys_real_t)1e-30) {
            continue;
        }

        const temsys_real_t beta = (temsys_real_t)2.0 / v_norm_sq;
        for (size_t j = k + 1u; j < n; ++j) {
            temsys_real_t dot = u0 * a[k][j];
            for (size_t i = k + 1u; i < m; ++i) {
                dot += a[i][k] * a[i][j];
            }
            const temsys_real_t scale = beta * dot;
            a[k][j] -= scale * u0;
            for (size_t i = k + 1u; i < m; ++i) {
                a[i][j] -= scale * a[i][k];
            }
        }
        a[k][k] = -sign * norm;
        for (size_t i = k + 1u; i < m; ++i) {
            a[i][k] = (temsys_real_t)0.0;
        }
    }

    /* Enforce non-negative diagonal on R for consistent lower-triangular factor S = R^T. */
    for (size_t i = 0u; i < n; ++i) {
        if (a[i][i] < (temsys_real_t)0.0) {
            for (size_t j = i; j < n; ++j) {
                a[i][j] = -a[i][j];
            }
        }
    }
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
    for (size_t i = 0u; i < ekf->dim; ++i) {
        if (!TEMSYS_ISFINITE(state[i])) {
            ekf->fault_flags |= TEMSYS_FAULT_NON_FINITE_INPUT;
            temsys_port_notify_fault("obs_ekf", TEMSYS_FAULT_NON_FINITE_INPUT);
            return TEMSYS_ERR_NON_FINITE;
        }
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
    temsys_real_t x_next[OBS_EKF_MAX_DIM];
    /* Reuse the bottom half of compound matrix A to hold F (n x n) and bound stack usage. */
    temsys_real_t a[2u * OBS_EKF_MAX_DIM][OBS_EKF_MAX_DIM];
    memset(a, 0, sizeof(a));
    temsys_real_t *f_mat = &a[OBS_EKF_MAX_DIM][0];

    const temsys_status_t cb_st = ekf->predict_fn(ekf->x, control_u, dt_s, x_next, f_mat, ekf->user_ctx);
    if (cb_st != TEMSYS_OK) {
        return cb_st;
    }

#if TEMSYS_ENABLE_SAFETY_CHECKS
    for (size_t i = 0u; i < n; ++i) {
        if (!TEMSYS_ISFINITE(x_next[i])) {
            ekf->fault_flags |= TEMSYS_FAULT_NON_FINITE_INPUT;
            temsys_port_notify_fault("obs_ekf", TEMSYS_FAULT_NON_FINITE_INPUT);
            return TEMSYS_ERR_NON_FINITE;
        }
    }
    for (size_t i = 0u; i < (n * n); ++i) {
        if (!TEMSYS_ISFINITE(f_mat[i])) {
            ekf->fault_flags |= TEMSYS_FAULT_NON_FINITE_INPUT;
            temsys_port_notify_fault("obs_ekf", TEMSYS_FAULT_NON_FINITE_INPUT);
            return TEMSYS_ERR_NON_FINITE;
        }
    }
#endif

    /* Form compound matrix A = [ (F * S)^T ; diag(q_std * sqrt(dt)) ] of size (2n x n). */
    for (size_t i = 0u; i < n; ++i) {
        for (size_t j = 0u; j < n; ++j) {
            temsys_real_t sum = (temsys_real_t)0.0;
            for (size_t k = 0u; k < n; ++k) {
                sum += f_mat[(i * n) + k] * ekf->s[k][j];
            }
            /* Store (F * S)^T in rows 0..n-1. */
            a[j][i] = sum;
        }
    }

    memset(&a[n][0], 0, sizeof(temsys_real_t) * ((2u * OBS_EKF_MAX_DIM) - n) * OBS_EKF_MAX_DIM);
    const temsys_real_t sqrt_dt = TEMSYS_SQRT(dt_s);
    for (size_t i = 0u; i < n; ++i) {
        a[n + i][i] = ekf->q_std[i] * sqrt_dt;
    }

    householder_qr(2u * n, n, a);

    for (size_t i = 0u; i < n; ++i) {
        ekf->x[i] = x_next[i];
        for (size_t j = 0u; j < n; ++j) {
            /* S_new = R^T (lower triangular). */
            ekf->s[i][j] = (j <= i) ? a[j][i] : (temsys_real_t)0.0;
        }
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
        ekf->fault_flags |= TEMSYS_FAULT_NON_FINITE_INPUT;
        temsys_port_notify_fault("obs_ekf", TEMSYS_FAULT_NON_FINITE_INPUT);
        return TEMSYS_ERR_NON_FINITE;
    }
#endif

    const size_t n = ekf->dim;
    temsys_real_t h_pred = (temsys_real_t)0.0;
    temsys_real_t h_row[OBS_EKF_MAX_DIM];

    const temsys_status_t cb_st = meas_fn(ekf->x, &h_pred, h_row, user_ctx);
    if (cb_st != TEMSYS_OK) {
        return cb_st;
    }

#if TEMSYS_ENABLE_SAFETY_CHECKS
    if (!TEMSYS_ISFINITE(h_pred)) {
        ekf->fault_flags |= TEMSYS_FAULT_NON_FINITE_INPUT;
        temsys_port_notify_fault("obs_ekf", TEMSYS_FAULT_NON_FINITE_INPUT);
        return TEMSYS_ERR_NON_FINITE;
    }
    for (size_t i = 0u; i < n; ++i) {
        if (!TEMSYS_ISFINITE(h_row[i])) {
            ekf->fault_flags |= TEMSYS_FAULT_NON_FINITE_INPUT;
            temsys_port_notify_fault("obs_ekf", TEMSYS_FAULT_NON_FINITE_INPUT);
            return TEMSYS_ERR_NON_FINITE;
        }
    }
#endif

    /* v = S^T * H^T */
    temsys_real_t v[OBS_EKF_MAX_DIM];
    temsys_real_t v_sq = (temsys_real_t)0.0;
    for (size_t j = 0u; j < n; ++j) {
        temsys_real_t sum = (temsys_real_t)0.0;
        for (size_t i = 0u; i < n; ++i) {
            sum += ekf->s[i][j] * h_row[i];
        }
        v[j] = sum;
        v_sq += sum * sum;
    }

    const temsys_real_t s_inn = v_sq + (meas_std_r * meas_std_r);
    if (s_inn <= (temsys_real_t)1e-18) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    const temsys_real_t nu = measurement - h_pred;

    if (ekf->gate_sigma_sq > (temsys_real_t)0.0 &&
        (nu * nu) > (ekf->gate_sigma_sq * s_inn)) {
        ekf->fault_flags |= TEMSYS_FAULT_OUT_OF_RANGE;
        temsys_port_notify_fault("obs_ekf", TEMSYS_FAULT_OUT_OF_RANGE);
        return TEMSYS_ERR_FAULT_ACTIVE;
    }

    /* sv = S * v = P * H^T */
    temsys_real_t sv[OBS_EKF_MAX_DIM];
    for (size_t i = 0u; i < n; ++i) {
        temsys_real_t sum = (temsys_real_t)0.0;
        for (size_t j = 0u; j < n; ++j) {
            sum += ekf->s[i][j] * v[j];
        }
        sv[i] = sum;
    }

    const temsys_real_t inv_s = (temsys_real_t)1.0 / s_inn;
    const temsys_real_t gamma = (temsys_real_t)1.0 / (s_inn + (meas_std_r * TEMSYS_SQRT(s_inn)));

    for (size_t i = 0u; i < n; ++i) {
        ekf->x[i] += (inv_s * nu) * sv[i];
        for (size_t j = 0u; j < n; ++j) {
            ekf->s[i][j] -= (gamma * sv[i]) * v[j];
        }
    }
    return TEMSYS_OK;
}
