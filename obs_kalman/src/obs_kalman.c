/**
 * @file obs_kalman.c
 * @brief Linear Kalman observer implementation.
 */

#include "obs_kalman.h"
#include "temsys_port.h"
#include <string.h>

#if TEMSYS_ENABLE_DYNAMIC_ALLOC
#include <stdlib.h>
#endif

#define OBS_KALMAN_HIST_STRIDE 16u

static temsys_real_t *obs_kalman_hist_slot(struct obs_kalman_t *dev, size_t idx)
{
    return &dev->history_buf[idx * OBS_KALMAN_HIST_STRIDE];
}

static void obs_kalman_hist_store_state(temsys_real_t *slot, const struct obs_kalman_t *dev)
{
    for (size_t i = 0u; i < OBS_KALMAN_MAX_DIM; ++i) {
        slot[4u + i] = dev->x[i];
    }
    for (size_t r = 0u; r < OBS_KALMAN_MAX_DIM; ++r) {
        for (size_t c = 0u; c < OBS_KALMAN_MAX_DIM; ++c) {
            slot[7u + (r * OBS_KALMAN_MAX_DIM) + c] = dev->p[r][c];
        }
    }
}

static void obs_kalman_hist_load_state(struct obs_kalman_t *dev, const temsys_real_t *slot)
{
    for (size_t i = 0u; i < OBS_KALMAN_MAX_DIM; ++i) {
        dev->x[i] = slot[4u + i];
    }
    for (size_t r = 0u; r < OBS_KALMAN_MAX_DIM; ++r) {
        for (size_t c = 0u; c < OBS_KALMAN_MAX_DIM; ++c) {
            dev->p[r][c] = slot[7u + (r * OBS_KALMAN_MAX_DIM) + c];
        }
    }
}

static void obs_kalman_hist_push(struct obs_kalman_t *dev,
                                 temsys_real_t dt_or_tag,
                                 size_t state_index,
                                 temsys_real_t measurement,
                                 temsys_real_t meas_var_r)
{
    if (dev->history_len == 0u || dev->history_buf == NULL) {
        return;
    }
    if (dev->history_count == 0u) {
        dev->history_head = 0u;
        dev->history_count = 1u;
    } else {
        dev->history_head = (dev->history_head + 1u) % dev->history_len;
        if (dev->history_count < dev->history_len) {
            dev->history_count++;
        }
    }
    temsys_real_t *slot = obs_kalman_hist_slot(dev, dev->history_head);
    slot[0] = dt_or_tag;
    slot[1] = (temsys_real_t)state_index;
    slot[2] = measurement;
    slot[3] = meas_var_r;
    obs_kalman_hist_store_state(slot, dev);
}

static void obs_kalman_hist_reset(struct obs_kalman_t *dev)
{
    dev->history_head = 0u;
    dev->history_count = 0u;
    if (dev->history_len > 0u && dev->history_buf != NULL) {
        obs_kalman_hist_push(dev, (temsys_real_t)0.0, 0u, (temsys_real_t)0.0, (temsys_real_t)0.0);
    }
}

static void obs_kalman_reset_matrices(struct obs_kalman_t *dev)
{
    memset(dev->x, 0, sizeof(dev->x));
    memset(dev->p, 0, sizeof(dev->p));
    const size_t n = (dev->dim <= OBS_KALMAN_MAX_DIM) ? dev->dim : OBS_KALMAN_MAX_DIM;
    for (size_t i = 0u; i < n; ++i) {
        dev->p[i][i] = dev->init_cov;
    }
    obs_kalman_hist_reset(dev);
}

static void obs_kalman_predict_step(struct obs_kalman_t *obs, temsys_real_t dt_s)
{
    const temsys_real_t q = obs->q_intensity;

    if (obs->model == OBS_KALMAN_MODEL_1D) {
        obs->p[0][0] += q * dt_s;
        return;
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
        return;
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
}

static temsys_status_t obs_kalman_update_step(struct obs_kalman_t *obs,
                                              size_t state_index,
                                              temsys_real_t measurement,
                                              temsys_real_t meas_var_r,
                                              bool report_fault)
{
    const size_t n = obs->dim;
    const temsys_real_t y = measurement - obs->x[state_index];
    const temsys_real_t s = obs->p[state_index][state_index] + meas_var_r;
    if (!TEMSYS_ISFINITE(s) || s <= (temsys_real_t)1e-12) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    if (obs->gate_sigma_sq > (temsys_real_t)0.0 && ((y * y) > (obs->gate_sigma_sq * s))) {
        if (report_fault) {
            obs->fault_flags |= TEMSYS_FAULT_OUT_OF_RANGE;
            temsys_port_notify_fault("obs_kalman", obs->fault_flags);
        }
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

static temsys_status_t obs_kalman_setup(struct obs_kalman_t *dev,
                                        const obs_kalman_config_t *config,
                                        temsys_real_t *history_buf)
{
    if ((config->model != OBS_KALMAN_MODEL_1D &&
         config->model != OBS_KALMAN_MODEL_CV &&
         config->model != OBS_KALMAN_MODEL_CA) ||
        !TEMSYS_ISFINITE(config->process_noise) || config->process_noise < (temsys_real_t)0.0 ||
        !TEMSYS_ISFINITE(config->initial_cov) || config->initial_cov < (temsys_real_t)0.0 ||
        !TEMSYS_ISFINITE(config->gate_sigma) ||
        (config->history_len > 0u && history_buf == NULL)) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    dev->model = config->model;
    dev->dim = (size_t)config->model;
    dev->q_intensity = config->process_noise;
    dev->init_cov = (config->initial_cov > (temsys_real_t)0.0) ? config->initial_cov : (temsys_real_t)1.0;
    dev->gate_sigma_sq = (config->gate_sigma > (temsys_real_t)0.0)
                             ? (config->gate_sigma * config->gate_sigma)
                             : (temsys_real_t)0.0;
    dev->history_len = config->history_len;
    dev->history_buf = (config->history_len > 0u) ? history_buf : NULL;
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
    struct obs_kalman_t *dev = storage;
    dev->owns_struct = false;
    dev->owns_history = false;

    const temsys_status_t status = obs_kalman_setup(dev, config, config->history_buffer);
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

    temsys_real_t *hist_buf = config->history_buffer;
    bool owns_history = false;
    if (config->history_len > 0u && hist_buf == NULL) {
        const size_t elems = OBS_KALMAN_HISTORY_BUFFER_SIZE(config->history_len);
        hist_buf = (temsys_real_t *)calloc(elems, sizeof(temsys_real_t));
        if (hist_buf == NULL) {
            free(dev);
            return TEMSYS_ERR_NO_MEM;
        }
        owns_history = true;
    }

    dev->owns_struct = true;
    dev->owns_history = owns_history;
    const temsys_status_t status = obs_kalman_setup(dev, config, hist_buf);
    if (status != TEMSYS_OK) {
        if (owns_history) {
            free(hist_buf);
        }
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
    if (obs->owns_history) {
        free(obs->history_buf);
    }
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
    obs_kalman_hist_reset(obs);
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

    obs_kalman_predict_step(obs, dt_s);
    obs_kalman_hist_push(obs, dt_s, 0u, (temsys_real_t)0.0, (temsys_real_t)0.0);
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

    const temsys_status_t st = obs_kalman_update_step(obs, state_index, measurement, meas_var_r, true);
    if (st == TEMSYS_OK) {
        obs_kalman_hist_push(obs, (temsys_real_t)-1.0, state_index, measurement, meas_var_r);
    }
    return st;
}

temsys_status_t obs_kalman_update(obs_kalman_handle_t obs,
                                  temsys_real_t measurement,
                                  temsys_real_t meas_var_r)
{
    return obs_kalman_update_state(obs, 0u, measurement, meas_var_r);
}

static bool obs_kalman_hist_find_target(struct obs_kalman_t *obs,
                                        temsys_real_t delay_s,
                                        size_t *out_steps_back,
                                        size_t *out_idx)
{
    temsys_real_t elapsed = (temsys_real_t)0.0;
    temsys_real_t best_err = TEMSYS_REAL_MAX;
    size_t best_steps_back = 0u;
    size_t best_idx = obs->history_head;

    for (size_t b = 0u; b < obs->history_count; ++b) {
        const size_t idx = (obs->history_head + obs->history_len - b) % obs->history_len;
        const temsys_real_t err = TEMSYS_FABS(elapsed - delay_s);
        if (err < best_err) {
            best_err = err;
            best_steps_back = b;
            best_idx = idx;
        }
        const temsys_real_t *slot = obs_kalman_hist_slot(obs, idx);
        if (slot[0] > (temsys_real_t)0.0) {
            elapsed += slot[0];
        }
    }

    /* Total stored time span equals elapsed minus the oldest slot's dt (which predates the oldest snapshot). */
    const size_t oldest_idx = (obs->history_head + obs->history_len - (obs->history_count - 1u)) % obs->history_len;
    const temsys_real_t oldest_dt = obs_kalman_hist_slot(obs, oldest_idx)[0];
    const temsys_real_t total_span = (oldest_dt > (temsys_real_t)0.0) ? (elapsed - oldest_dt) : elapsed;
    const temsys_real_t tol = (total_span * (temsys_real_t)1e-4) + (temsys_real_t)1e-6;

    if (delay_s > (total_span + tol)) {
        return false;
    }

    *out_steps_back = best_steps_back;
    *out_idx = best_idx;
    return true;
}

static void obs_kalman_hist_insert_and_replay(struct obs_kalman_t *obs,
                                              size_t best_steps_back,
                                              size_t best_idx,
                                              size_t state_index,
                                              temsys_real_t measurement,
                                              temsys_real_t meas_var_r)
{
    const size_t len = obs->history_len;
    const size_t old_head = obs->history_head;

    /* Shift newer records forward by one slot so the delayed update is preserved chronologically. */
    for (size_t b = 0u; b < best_steps_back; ++b) {
        const size_t src_idx = (old_head + len - b) % len;
        const size_t dst_idx = (src_idx + 1u) % len;
        memcpy(obs_kalman_hist_slot(obs, dst_idx),
               obs_kalman_hist_slot(obs, src_idx),
               sizeof(temsys_real_t) * OBS_KALMAN_HIST_STRIDE);
    }

    const size_t insert_idx = (best_idx + 1u) % len;
    temsys_real_t *ins_slot = obs_kalman_hist_slot(obs, insert_idx);
    ins_slot[0] = (temsys_real_t)-1.0;
    ins_slot[1] = (temsys_real_t)state_index;
    ins_slot[2] = measurement;
    ins_slot[3] = meas_var_r;
    obs_kalman_hist_store_state(ins_slot, obs);

    obs->history_head = (old_head + 1u) % len;
    if (obs->history_count < len) {
        obs->history_count++;
    }

    /* Re-propagate shifted newer slots from best_steps_back - 1 down to 0 (newest). */
    for (size_t step = best_steps_back; step > 0u; --step) {
        const size_t b = step - 1u;
        const size_t idx = (obs->history_head + len - b) % len;
        temsys_real_t *slot = obs_kalman_hist_slot(obs, idx);
        if (slot[0] > (temsys_real_t)0.0) {
            obs_kalman_predict_step(obs, slot[0]);
        } else if (slot[0] < (temsys_real_t)0.0) {
            const size_t replay_idx = (size_t)TEMSYS_ROUND(slot[1]);
            if (replay_idx < obs->dim) {
                (void)obs_kalman_update_step(obs, replay_idx, slot[2], slot[3], false);
            }
        }
        obs_kalman_hist_store_state(slot, obs);
    }
}

temsys_status_t obs_kalman_update_delayed(obs_kalman_handle_t obs,
                                          size_t state_index,
                                          temsys_real_t measurement,
                                          temsys_real_t meas_var_r,
                                          temsys_real_t delay_s)
{
    if (obs == NULL || state_index >= obs->dim ||
        !TEMSYS_ISFINITE(meas_var_r) || meas_var_r <= (temsys_real_t)0.0) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!obs->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

#if TEMSYS_ENABLE_SAFETY_CHECKS
    if (!TEMSYS_ISFINITE(delay_s)) {
        obs->fault_flags |= TEMSYS_FAULT_NON_FINITE_INPUT;
        temsys_port_notify_fault("obs_kalman", obs->fault_flags);
        return TEMSYS_ERR_NON_FINITE;
    }
#else
    if (!TEMSYS_ISFINITE(delay_s)) {
        return TEMSYS_ERR_INVALID_ARG;
    }
#endif

    if (delay_s < (temsys_real_t)0.0) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (delay_s == (temsys_real_t)0.0) {
        return obs_kalman_update_state(obs, state_index, measurement, meas_var_r);
    }
    if (obs->history_len == 0u || obs->history_buf == NULL) {
        return TEMSYS_ERR_NOT_SUPPORTED;
    }

#if TEMSYS_ENABLE_SAFETY_CHECKS
    if (!TEMSYS_ISFINITE(measurement)) {
        obs->fault_flags |= TEMSYS_FAULT_NON_FINITE_INPUT;
        temsys_port_notify_fault("obs_kalman", obs->fault_flags);
        return TEMSYS_ERR_NON_FINITE;
    }
#endif

    size_t best_steps_back = 0u;
    size_t best_idx = 0u;
    if (obs->history_count == 0u ||
        !obs_kalman_hist_find_target(obs, delay_s, &best_steps_back, &best_idx)) {
        obs->fault_flags |= TEMSYS_FAULT_OUT_OF_RANGE;
        temsys_port_notify_fault("obs_kalman", obs->fault_flags);
        return TEMSYS_ERR_FAULT_ACTIVE;
    }

    /* Save current state in case the delayed measurement is gated or invalid. */
    temsys_real_t saved_x[OBS_KALMAN_MAX_DIM];
    temsys_real_t saved_p[OBS_KALMAN_MAX_DIM][OBS_KALMAN_MAX_DIM];
    memcpy(saved_x, obs->x, sizeof(saved_x));
    memcpy(saved_p, obs->p, sizeof(saved_p));

    obs_kalman_hist_load_state(obs, obs_kalman_hist_slot(obs, best_idx));

    const temsys_status_t st = obs_kalman_update_step(obs, state_index, measurement, meas_var_r, true);
    if (st != TEMSYS_OK) {
        memcpy(obs->x, saved_x, sizeof(saved_x));
        memcpy(obs->p, saved_p, sizeof(saved_p));
        return st;
    }

    obs_kalman_hist_insert_and_replay(obs, best_steps_back, best_idx,
                                      state_index, measurement, meas_var_r);
    return TEMSYS_OK;
}
