/**
 * @file ctrl_dtc.c
 * @brief Generic decoupled Dead-Time Compensator (Smith predictor + mismatch filter).
 */

#include "ctrl_dtc.h"
#include "temsys_port.h"
#include <string.h>

struct ctrl_dtc_t {
    ctrl_dtc_model_t model;
    temsys_real_t dt;
    temsys_real_t kp;
    /* First-order exact ZOH coeffs. */
    temsys_real_t fo_a;
    temsys_real_t fo_b;
    /* Second-order parameters. */
    temsys_real_t wn_sq;
    temsys_real_t two_zeta_wn;
    /* Mismatch filter coeff: d_filt = alpha * d_filt + (1 - alpha) * d. */
    temsys_real_t mismatch_alpha;
    /* Internal states. */
    temsys_real_t ym;
    temsys_real_t dym;
    temsys_real_t mismatch_filt;
    size_t delay_steps;
    size_t buf_len;
    size_t head;
    temsys_real_t *delay_buf;
    temsys_fault_flags_t fault_flags;
    bool is_initialized;
};

TEMSYS_STATIC_ASSERT(sizeof(ctrl_dtc_storage_t) >= sizeof(struct ctrl_dtc_t), ctrl_dtc_storage_size);

static void ctrl_dtc_step_so_rk4(struct ctrl_dtc_t *dev, temsys_real_t u)
{
    const temsys_real_t dt = dev->dt;
    const temsys_real_t kp_u = dev->kp * u;
    const temsys_real_t wn2 = dev->wn_sq;
    const temsys_real_t c = dev->two_zeta_wn;

    const temsys_real_t y0 = dev->ym;
    const temsys_real_t v0 = dev->dym;

    const temsys_real_t k1y = v0;
    const temsys_real_t k1v = (wn2 * (kp_u - y0)) - (c * v0);

    const temsys_real_t y1 = y0 + ((temsys_real_t)0.5 * dt * k1y);
    const temsys_real_t v1 = v0 + ((temsys_real_t)0.5 * dt * k1v);
    const temsys_real_t k2y = v1;
    const temsys_real_t k2v = (wn2 * (kp_u - y1)) - (c * v1);

    const temsys_real_t y2 = y0 + ((temsys_real_t)0.5 * dt * k2y);
    const temsys_real_t v2 = v0 + ((temsys_real_t)0.5 * dt * k2v);
    const temsys_real_t k3y = v2;
    const temsys_real_t k3v = (wn2 * (kp_u - y2)) - (c * v2);

    const temsys_real_t y3 = y0 + (dt * k3y);
    const temsys_real_t v3 = v0 + (dt * k3v);
    const temsys_real_t k4y = v3;
    const temsys_real_t k4v = (wn2 * (kp_u - y3)) - (c * v3);

    dev->ym  = y0 + ((dt / (temsys_real_t)6.0) * (k1y + ((temsys_real_t)2.0 * (k2y + k3y)) + k4y));
    dev->dym = v0 + ((dt / (temsys_real_t)6.0) * (k1v + ((temsys_real_t)2.0 * (k2v + k3v)) + k4v));
}

temsys_status_t ctrl_dtc_init(ctrl_dtc_storage_t *storage,
                              const ctrl_dtc_config_t *config,
                              ctrl_dtc_handle_t *ret_dtc)
{
    if (storage == NULL || config == NULL || ret_dtc == NULL || config->delay_buffer == NULL ||
        (config->model != CTRL_DTC_MODEL_FIRST_ORDER && config->model != CTRL_DTC_MODEL_SECOND_ORDER) ||
        !TEMSYS_ISFINITE(config->sample_period_s) || config->sample_period_s <= (temsys_real_t)0.0 ||
        !TEMSYS_ISFINITE(config->plant_gain) ||
        !TEMSYS_ISFINITE(config->mismatch_filter_tau_s) || config->mismatch_filter_tau_s < (temsys_real_t)0.0) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    memset(storage, 0, sizeof(*storage));
    struct ctrl_dtc_t *dev = (struct ctrl_dtc_t *)(void *)storage->bytes;
    dev->model = config->model;
    dev->dt = config->sample_period_s;
    dev->kp = config->plant_gain;

    if (config->model == CTRL_DTC_MODEL_FIRST_ORDER) {
        if (!TEMSYS_ISFINITE(config->plant_time_constant_s) || config->plant_time_constant_s <= (temsys_real_t)0.0) {
            memset(storage, 0, sizeof(*storage));
            return TEMSYS_ERR_INVALID_ARG;
        }
        dev->fo_a = TEMSYS_EXP(-dev->dt / config->plant_time_constant_s);
        dev->fo_b = dev->kp * ((temsys_real_t)1.0 - dev->fo_a);
    } else {
        if (!TEMSYS_ISFINITE(config->plant_natural_freq_rad_s) || config->plant_natural_freq_rad_s <= (temsys_real_t)0.0 ||
            !TEMSYS_ISFINITE(config->plant_damping_ratio) || config->plant_damping_ratio < (temsys_real_t)0.0) {
            memset(storage, 0, sizeof(*storage));
            return TEMSYS_ERR_INVALID_ARG;
        }
        dev->wn_sq = config->plant_natural_freq_rad_s * config->plant_natural_freq_rad_s;
        dev->two_zeta_wn = (temsys_real_t)2.0 * config->plant_damping_ratio * config->plant_natural_freq_rad_s;
    }

    dev->mismatch_alpha = (config->mismatch_filter_tau_s > (temsys_real_t)0.0)
                              ? (config->mismatch_filter_tau_s / (config->mismatch_filter_tau_s + dev->dt))
                              : (temsys_real_t)0.0;

    dev->delay_steps = config->delay_steps;
    dev->buf_len = config->delay_steps + 1u;
    dev->delay_buf = config->delay_buffer;
    memset(dev->delay_buf, 0, sizeof(temsys_real_t) * dev->buf_len);
    dev->head = 0u;
    dev->ym = (temsys_real_t)0.0;
    dev->dym = (temsys_real_t)0.0;
    dev->mismatch_filt = (temsys_real_t)0.0;
    dev->fault_flags = TEMSYS_FAULT_NONE;
    dev->is_initialized = true;

    *ret_dtc = dev;
    return TEMSYS_OK;
}

temsys_status_t ctrl_dtc_deinit(ctrl_dtc_handle_t dtc)
{
    if (dtc == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!dtc->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    dtc->is_initialized = false;
    return TEMSYS_OK;
}

temsys_status_t ctrl_dtc_reset(ctrl_dtc_handle_t dtc)
{
    if (dtc == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!dtc->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    memset(dtc->delay_buf, 0, sizeof(temsys_real_t) * dtc->buf_len);
    dtc->head = 0u;
    dtc->ym = (temsys_real_t)0.0;
    dtc->dym = (temsys_real_t)0.0;
    dtc->mismatch_filt = (temsys_real_t)0.0;
    dtc->fault_flags = TEMSYS_FAULT_NONE;
    return TEMSYS_OK;
}

temsys_status_t ctrl_dtc_get_fault_flags(ctrl_dtc_handle_t dtc, temsys_fault_flags_t *out_flags)
{
    if (dtc == NULL || out_flags == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!dtc->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    *out_flags = dtc->fault_flags;
    return TEMSYS_OK;
}

temsys_status_t ctrl_dtc_clear_fault_flags(ctrl_dtc_handle_t dtc)
{
    if (dtc == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!dtc->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    dtc->fault_flags = TEMSYS_FAULT_NONE;
    return TEMSYS_OK;
}

temsys_status_t ctrl_dtc_compensate(ctrl_dtc_handle_t dtc,
                                    temsys_real_t measured_y,
                                    temsys_real_t *out_compensated_y)
{
    if (dtc == NULL || out_compensated_y == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!dtc->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
#if TEMSYS_ENABLE_SAFETY_CHECKS
    if (!TEMSYS_ISFINITE(measured_y)) {
        dtc->fault_flags |= TEMSYS_FAULT_NON_FINITE_INPUT;
        temsys_port_notify_fault("ctrl_dtc", dtc->fault_flags);
        return TEMSYS_ERR_NON_FINITE;
    }
#endif

    const size_t delayed_idx = (dtc->head + dtc->buf_len - dtc->delay_steps) % dtc->buf_len;
    const temsys_real_t ym_delayed = dtc->delay_buf[delayed_idx];
    const temsys_real_t mismatch = measured_y - ym_delayed;

    if (dtc->mismatch_alpha > (temsys_real_t)0.0) {
        dtc->mismatch_filt = (dtc->mismatch_alpha * dtc->mismatch_filt) +
                             (((temsys_real_t)1.0 - dtc->mismatch_alpha) * mismatch);
    } else {
        dtc->mismatch_filt = mismatch;
    }

    *out_compensated_y = dtc->ym + dtc->mismatch_filt;
    return TEMSYS_OK;
}

temsys_status_t ctrl_dtc_update_control(ctrl_dtc_handle_t dtc, temsys_real_t applied_u)
{
    if (dtc == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!dtc->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
#if TEMSYS_ENABLE_SAFETY_CHECKS
    if (!TEMSYS_ISFINITE(applied_u)) {
        dtc->fault_flags |= TEMSYS_FAULT_NON_FINITE_INPUT;
        temsys_port_notify_fault("ctrl_dtc", dtc->fault_flags);
        return TEMSYS_ERR_NON_FINITE;
    }
#endif

    if (dtc->model == CTRL_DTC_MODEL_FIRST_ORDER) {
        dtc->ym = (dtc->fo_a * dtc->ym) + (dtc->fo_b * applied_u);
    } else {
        ctrl_dtc_step_so_rk4(dtc, applied_u);
    }

    dtc->head = (dtc->head + 1u) % dtc->buf_len;
    dtc->delay_buf[dtc->head] = dtc->ym;
    return TEMSYS_OK;
}

temsys_status_t ctrl_dtc_get_model_output(ctrl_dtc_handle_t dtc, temsys_real_t *out_model_y)
{
    if (dtc == NULL || out_model_y == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!dtc->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    *out_model_y = dtc->ym;
    return TEMSYS_OK;
}
