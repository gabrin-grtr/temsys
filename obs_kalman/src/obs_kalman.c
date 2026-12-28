/**
 * @file obs_kalman.c
 * @brief Linear Kalman observer implementation.
 */

#include "obs_kalman.h"
#include "obs_kalman_priv.h"
#include "temsys_port.h"
#include <string.h>

#if TEMSYS_ENABLE_DYNAMIC_ALLOC
#include <stdlib.h>
#endif

static void obs_kalman_reset_matrices(struct obs_kalman_t *dev)
{
    memset(dev->x, 0, sizeof(dev->x));
    memset(dev->p, 0, sizeof(dev->p));
    for (size_t i = 0u; i < dev->dim; ++i) {
        dev->p[i][i] = dev->init_cov;
    }
}

static temsys_status_t obs_kalman_setup(struct obs_kalman_t *dev, const obs_kalman_config_t *config)
{
    if ((config->model != OBS_KALMAN_MODEL_1D &&
         config->model != OBS_KALMAN_MODEL_CV &&
         config->model != OBS_KALMAN_MODEL_CA) ||
        !TEMSYS_ISFINITE(config->process_noise) || config->process_noise < (temsys_real_t)0.0 ||
        !TEMSYS_ISFINITE(config->initial_cov) || config->initial_cov < (temsys_real_t)0.0 ||
        !TEMSYS_ISFINITE(config->gate_sigma)) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    dev->model = config->model;
    dev->dim = (size_t)config->model;
    dev->q_intensity = config->process_noise;
    dev->init_cov = (config->initial_cov > (temsys_real_t)0.0) ? config->initial_cov : (temsys_real_t)1.0;
    dev->gate_sigma_sq = (config->gate_sigma > (temsys_real_t)0.0)
                             ? (config->gate_sigma * config->gate_sigma)
                             : (temsys_real_t)0.0;
    obs_kalman_reset_matrices(dev);
    dev->fault_flags = TEMSYS_FAULT_NONE;
    dev->is_initialized = true;
    return TEMSYS_OK;
}

temsys_status_t obs_kalman_init(obs_kalman_storage_t *storage,
                                const obs_kalman_config_t *config,
                                obs_kalman_handle_t *ret_obs)
{
    if (storage == NULL || config == NULL || ret_obs == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    memset(storage, 0, sizeof(*storage));
    struct obs_kalman_t *dev = (struct obs_kalman_t *)(void *)storage->bytes;
    dev->owns_struct = false;

    const temsys_status_t status = obs_kalman_setup(dev, config);
    if (status != TEMSYS_OK) {
        memset(storage, 0, sizeof(*storage));
        return status;
    }

    *ret_obs = dev;
    return TEMSYS_OK;
}

temsys_status_t obs_kalman_deinit(obs_kalman_handle_t obs)
{
    if (obs == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!obs->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    obs->is_initialized = false;
    return TEMSYS_OK;
}

#if TEMSYS_ENABLE_DYNAMIC_ALLOC
temsys_status_t obs_kalman_create(const obs_kalman_config_t *config, obs_kalman_handle_t *ret_obs)
{
    if (config == NULL || ret_obs == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    struct obs_kalman_t *dev = (struct obs_kalman_t *)calloc(1u, sizeof(struct obs_kalman_t));
    if (dev == NULL) {
        return TEMSYS_ERR_NO_MEM;
    }

    dev->owns_struct = true;
    const temsys_status_t status = obs_kalman_setup(dev, config);
    if (status != TEMSYS_OK) {
        free(dev);
        return status;
    }

    *ret_obs = dev;
    return TEMSYS_OK;
}

temsys_status_t obs_kalman_destroy(obs_kalman_handle_t obs)
{
    if (obs == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!obs->owns_struct) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    obs->is_initialized = false;
    free(obs);
    return TEMSYS_OK;
}
#endif

temsys_status_t obs_kalman_reset(obs_kalman_handle_t obs)
{
    if (obs == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!obs->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    obs_kalman_reset_matrices(obs);
    obs->fault_flags = TEMSYS_FAULT_NONE;
    return TEMSYS_OK;
}

temsys_status_t obs_kalman_set_state(obs_kalman_handle_t obs, const temsys_real_t *state)
{
    if (obs == NULL || state == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!obs->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    for (size_t i = 0u; i < obs->dim; ++i) {
        if (!TEMSYS_ISFINITE(state[i])) {
            return TEMSYS_ERR_NON_FINITE;
        }
    }
    for (size_t i = 0u; i < obs->dim; ++i) {
        obs->x[i] = state[i];
    }
    return TEMSYS_OK;
}

temsys_status_t obs_kalman_get_state(obs_kalman_handle_t obs, temsys_real_t *out_state)
{
    if (obs == NULL || out_state == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!obs->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    for (size_t i = 0u; i < obs->dim; ++i) {
        out_state[i] = obs->x[i];
    }
    return TEMSYS_OK;
}

temsys_status_t obs_kalman_get_covariance(obs_kalman_handle_t obs, temsys_real_t *out_p_row_major)
{
    if (obs == NULL || out_p_row_major == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!obs->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    for (size_t r = 0u; r < obs->dim; ++r) {
        for (size_t c = 0u; c < obs->dim; ++c) {
            out_p_row_major[(r * obs->dim) + c] = obs->p[r][c];
        }
    }
    return TEMSYS_OK;
}

temsys_status_t obs_kalman_get_fault_flags(obs_kalman_handle_t obs, temsys_fault_flags_t *out_flags)
{
    if (obs == NULL || out_flags == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!obs->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    *out_flags = obs->fault_flags;
    return TEMSYS_OK;
}

temsys_status_t obs_kalman_clear_fault_flags(obs_kalman_handle_t obs)
{
    if (obs == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!obs->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    obs->fault_flags = TEMSYS_FAULT_NONE;
    return TEMSYS_OK;
}

temsys_status_t obs_kalman_predict(obs_kalman_handle_t obs, temsys_real_t dt_s)
{
    if (obs == NULL || !TEMSYS_ISFINITE(dt_s) || dt_s <= (temsys_real_t)0.0) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!obs->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    const temsys_real_t q = obs->q_intensity;

    if (obs->model == OBS_KALMAN_MODEL_1D) {
        obs->p[0][0] += q * dt_s;
        return TEMSYS_OK;
    }

    if (obs->model == OBS_KALMAN_MODEL_CV) {
        const temsys_real_t dt = dt_s;
        const temsys_real_t dt2 = dt * dt;
        const temsys_real_t dt3 = dt2 * dt;

        obs->x[0] += obs->x[1] * dt;

        const temsys_real_t p00 = obs->p[0][0];
        const temsys_real_t p01 = obs->p[0][1];
        const temsys_real_t p10 = obs->p[1][0];
        const temsys_real_t p11 = obs->p[1][1];

        obs->p[0][0] = p00 + (dt * (p01 + p10)) + (dt2 * p11) + (q * dt3 / (temsys_real_t)3.0);
        const temsys_real_t new_p01 = p01 + (dt * p11) + (q * dt2 * (temsys_real_t)0.5);
        obs->p[0][1] = new_p01;
        obs->p[1][0] = new_p01;
        obs->p[1][1] = p11 + (q * dt);
        return TEMSYS_OK;
    }

    /* OBS_KALMAN_MODEL_CA (3 states: position, velocity, acceleration). */
    const temsys_real_t dt = dt_s;
    const temsys_real_t dt2 = dt * dt;
    const temsys_real_t half_dt2 = (temsys_real_t)0.5 * dt2;

    obs->x[0] += (obs->x[1] * dt) + (obs->x[2] * half_dt2);
    obs->x[1] += obs->x[2] * dt;

    temsys_real_t f[3][3] = {
        { (temsys_real_t)1.0, dt, half_dt2 },
        { (temsys_real_t)0.0, (temsys_real_t)1.0, dt },
        { (temsys_real_t)0.0, (temsys_real_t)0.0, (temsys_real_t)1.0 }
    };
    temsys_real_t fp[3][3];
    temsys_real_t next_p[3][3];

    for (size_t i = 0u; i < 3u; ++i) {
        for (size_t j = 0u; j < 3u; ++j) {
            fp[i][j] = (f[i][0] * obs->p[0][j]) + (f[i][1] * obs->p[1][j]) + (f[i][2] * obs->p[2][j]);
        }
    }
    for (size_t i = 0u; i < 3u; ++i) {
        for (size_t j = 0u; j < 3u; ++j) {
            next_p[i][j] = (fp[i][0] * f[j][0]) + (fp[i][1] * f[j][1]) + (fp[i][2] * f[j][2]);
        }
    }

    const temsys_real_t dt3 = dt2 * dt;
    const temsys_real_t dt4 = dt2 * dt2;
    const temsys_real_t dt5 = dt4 * dt;

    next_p[0][0] += q * (dt5 / (temsys_real_t)20.0);
    next_p[0][1] += q * (dt4 / (temsys_real_t)8.0);
    next_p[0][2] += q * (dt3 / (temsys_real_t)6.0);
    next_p[1][0] += q * (dt4 / (temsys_real_t)8.0);
    next_p[1][1] += q * (dt3 / (temsys_real_t)3.0);
    next_p[1][2] += q * (dt2 / (temsys_real_t)2.0);
    next_p[2][0] += q * (dt3 / (temsys_real_t)6.0);
    next_p[2][1] += q * (dt2 / (temsys_real_t)2.0);
    next_p[2][2] += q * dt;

    for (size_t i = 0u; i < 3u; ++i) {
        for (size_t j = i; j < 3u; ++j) {
            const temsys_real_t sym = (temsys_real_t)0.5 * (next_p[i][j] + next_p[j][i]);
            obs->p[i][j] = sym;
            obs->p[j][i] = sym;
        }
    }
    return TEMSYS_OK;
}

temsys_status_t obs_kalman_update_state(obs_kalman_handle_t obs,
                                        size_t state_index,
                                        temsys_real_t measurement,
                                        temsys_real_t meas_var_r)
{
    if (obs == NULL || state_index >= obs->dim ||
        !TEMSYS_ISFINITE(meas_var_r) || meas_var_r <= (temsys_real_t)0.0) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!obs->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

#if TEMSYS_ENABLE_SAFETY_CHECKS
    if (!TEMSYS_ISFINITE(measurement)) {
        obs->fault_flags |= TEMSYS_FAULT_NON_FINITE_INPUT;
        temsys_port_notify_fault("obs_kalman", obs->fault_flags);
        return TEMSYS_ERR_NON_FINITE;
    }
#endif

    const size_t n = obs->dim;
    const temsys_real_t y = measurement - obs->x[state_index];
    const temsys_real_t s = obs->p[state_index][state_index] + meas_var_r;
    if (!TEMSYS_ISFINITE(s) || s <= (temsys_real_t)1e-12) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    if (obs->gate_sigma_sq > (temsys_real_t)0.0 && ((y * y) > (obs->gate_sigma_sq * s))) {
        obs->fault_flags |= TEMSYS_FAULT_OUT_OF_RANGE;
        temsys_port_notify_fault("obs_kalman", obs->fault_flags);
        return TEMSYS_ERR_FAULT_ACTIVE;
    }

    const temsys_real_t inv_s = (temsys_real_t)1.0 / s;
    temsys_real_t k[OBS_KALMAN_MAX_DIM];
    for (size_t i = 0u; i < n; ++i) {
        k[i] = obs->p[i][state_index] * inv_s;
        obs->x[i] += k[i] * y;
    }

    /* Joseph-form covariance update for H = e_{state_index}^T:
     * P_new = (I - K*H) * P * (I - K*H)^T + K * R * K^T, then symmetrize. */
    temsys_real_t ikh[OBS_KALMAN_MAX_DIM][OBS_KALMAN_MAX_DIM];
    temsys_real_t tmp[OBS_KALMAN_MAX_DIM][OBS_KALMAN_MAX_DIM];
    temsys_real_t next_p[OBS_KALMAN_MAX_DIM][OBS_KALMAN_MAX_DIM];

    for (size_t i = 0u; i < n; ++i) {
        for (size_t j = 0u; j < n; ++j) {
            ikh[i][j] = ((i == j) ? (temsys_real_t)1.0 : (temsys_real_t)0.0) -
                        ((j == state_index) ? k[i] : (temsys_real_t)0.0);
        }
    }
    for (size_t i = 0u; i < n; ++i) {
        for (size_t j = 0u; j < n; ++j) {
            temsys_real_t acc = (temsys_real_t)0.0;
            for (size_t m = 0u; m < n; ++m) {
                acc += ikh[i][m] * obs->p[m][j];
            }
            tmp[i][j] = acc;
        }
    }
    for (size_t i = 0u; i < n; ++i) {
        for (size_t j = 0u; j < n; ++j) {
            temsys_real_t acc = (k[i] * k[j]) * meas_var_r;
            for (size_t m = 0u; m < n; ++m) {
                acc += tmp[i][m] * ikh[j][m];
            }
            next_p[i][j] = acc;
        }
    }

    for (size_t i = 0u; i < n; ++i) {
        for (size_t j = i; j < n; ++j) {
            temsys_real_t sym = (temsys_real_t)0.5 * (next_p[i][j] + next_p[j][i]);
            if (i == j && sym < (temsys_real_t)0.0) {
                sym = (temsys_real_t)0.0;
            }
            obs->p[i][j] = sym;
            obs->p[j][i] = sym;
        }
    }

    return TEMSYS_OK;
}

temsys_status_t obs_kalman_update(obs_kalman_handle_t obs,
                                  temsys_real_t measurement,
                                  temsys_real_t meas_var_r)
{
    return obs_kalman_update_state(obs, 0u, measurement, meas_var_r);
}
