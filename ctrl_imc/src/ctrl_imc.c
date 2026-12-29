/**
 * @file ctrl_imc.c
 * @brief IMC controller implementation.
 */

#include "ctrl_imc.h"
#include "temsys_port.h"
#include <string.h>

#if TEMSYS_ENABLE_DYNAMIC_ALLOC
#include <stdlib.h>
#endif

static void ctrl_imc_recompute_gains(struct ctrl_imc_t *dev, size_t ch)
{
    const temsys_real_t kp = dev->plant_gain[ch];
    const temsys_real_t tau_c = dev->control_time_constant_s[ch];

    if (dev->order == CTRL_IMC_ORDER_FIRST) {
        /* Tustin discretization of C(s) = (tau_p*s + 1) / (tau_c*kp*s). */
        const temsys_real_t denom = tau_c * kp;
        const temsys_real_t half_dt_term = dev->sample_period_s / (denom * (temsys_real_t)2.0);
        const temsys_real_t ratio_term = dev->plant_time_constant_s[ch] / denom;
        dev->k1[ch] = half_dt_term + ratio_term;
        dev->k2[ch] = half_dt_term - ratio_term;
        dev->k3[ch] = (temsys_real_t)0.0;
        dev->k_du[ch] = (temsys_real_t)0.0;
    } else {
        /* Second-order IMC with F(s) = 1 / (tau_c*s + 1)^2:
         * C(s) = (a2*s^2 + a1*s + 1) / (kp * s * (tau_c^2*s + 2*tau_c))
         * Tustin (g = 2/dt) yields exact incremental form:
         *   du[k] = k_du * du[k-1] + k1*e[k] + k2*e[k-1] + k3*e[k-2]
         */
        const temsys_real_t g = (temsys_real_t)2.0 / dev->sample_period_s;
        const temsys_real_t g2 = g * g;
        const temsys_real_t a1 = dev->plant_a1[ch];
        const temsys_real_t a2 = dev->plant_a2[ch];
        const temsys_real_t tc2_g2 = tau_c * tau_c * g2;
        const temsys_real_t two_tc_g = (temsys_real_t)2.0 * tau_c * g;
        const temsys_real_t d0 = kp * (tc2_g2 + two_tc_g);
        const temsys_real_t d2 = kp * (tc2_g2 - two_tc_g);
        const temsys_real_t inv_d0 = (temsys_real_t)1.0 / d0;

        dev->k1[ch] = ((a2 * g2) + (a1 * g) + (temsys_real_t)1.0) * inv_d0;
        dev->k2[ch] = ((temsys_real_t)2.0 - ((temsys_real_t)2.0 * a2 * g2)) * inv_d0;
        dev->k3[ch] = ((a2 * g2) - (a1 * g) + (temsys_real_t)1.0) * inv_d0;
        dev->k_du[ch] = d2 * inv_d0;
    }
}

static bool ctrl_imc_validate_global(const ctrl_imc_config_t *config, bool *out_meas_disabled)
{
    if ((config->order != CTRL_IMC_ORDER_FIRST && config->order != CTRL_IMC_ORDER_SECOND) ||
        !TEMSYS_ISFINITE(config->sample_period_s) || config->sample_period_s <= (temsys_real_t)0.0 ||
        !TEMSYS_ISFINITE(config->max_rate_per_s) || !TEMSYS_ISFINITE(config->safe_output)) {
        return false;
    }
    if (!TEMSYS_ISFINITE(config->meas_min) || !TEMSYS_ISFINITE(config->meas_max) ||
        !TEMSYS_ISFINITE(config->stale_sample_epsilon) || config->stale_sample_epsilon < (temsys_real_t)0.0 ||
        !TEMSYS_ISFINITE(config->plant_time_constant2_s) ||
        !TEMSYS_ISFINITE(config->plant_natural_freq_rad_s) ||
        !TEMSYS_ISFINITE(config->plant_damping_ratio)) {
        return false;
    }

    const bool meas_disabled = (config->meas_min == (temsys_real_t)0.0 &&
                                config->meas_max == (temsys_real_t)0.0);
    if (!meas_disabled && config->meas_max <= config->meas_min) {
        return false;
    }
    *out_meas_disabled = meas_disabled;
    return true;
}

static bool ctrl_imc_compute_plant_poly(const ctrl_imc_config_t *config,
                                        temsys_real_t tau_p,
                                        temsys_real_t *out_a1,
                                        temsys_real_t *out_a2)
{
    if (config->order == CTRL_IMC_ORDER_FIRST) {
        if (!TEMSYS_ISFINITE(tau_p) || tau_p <= (temsys_real_t)0.0) {
            return false;
        }
        *out_a1 = tau_p;
        *out_a2 = (temsys_real_t)0.0;
        return true;
    }
    if (config->plant_natural_freq_rad_s > (temsys_real_t)0.0) {
        if (config->plant_damping_ratio < (temsys_real_t)0.0) {
            return false;
        }
        const temsys_real_t wn = config->plant_natural_freq_rad_s;
        *out_a1 = ((temsys_real_t)2.0 * config->plant_damping_ratio) / wn;
        *out_a2 = (temsys_real_t)1.0 / (wn * wn);
        return true;
    }
    if (!TEMSYS_ISFINITE(tau_p) || tau_p <= (temsys_real_t)0.0 ||
        config->plant_time_constant2_s <= (temsys_real_t)0.0) {
        return false;
    }
    *out_a1 = tau_p + config->plant_time_constant2_s;
    *out_a2 = tau_p * config->plant_time_constant2_s;
    return true;
}

static temsys_status_t ctrl_imc_setup_channel(struct ctrl_imc_t *dev,
                                              const ctrl_imc_config_t *config,
                                              size_t i,
                                              bool scalar_unbounded)
{
    const temsys_real_t kp = (config->plant_gain_array != NULL)
                                 ? config->plant_gain_array[i] : config->plant_gain;
    const temsys_real_t tau_p = (config->plant_time_constant_s_array != NULL)
                                    ? config->plant_time_constant_s_array[i] : config->plant_time_constant_s;
    const temsys_real_t tau_c = (config->control_time_constant_s_array != NULL)
                                    ? config->control_time_constant_s_array[i] : config->control_time_constant_s;
    const temsys_real_t o_min = scalar_unbounded ? -TEMSYS_REAL_MAX
                                                 : ((config->out_min_array != NULL) ? config->out_min_array[i] : config->out_min);
    const temsys_real_t o_max = scalar_unbounded ? TEMSYS_REAL_MAX
                                                 : ((config->out_max_array != NULL) ? config->out_max_array[i] : config->out_max);

    if (!TEMSYS_ISFINITE(kp) || !TEMSYS_ISFINITE(tau_c) ||
        !TEMSYS_ISFINITE(o_min) || !TEMSYS_ISFINITE(o_max) ||
        TEMSYS_FABS(kp) < (temsys_real_t)1e-6 ||
        tau_c <= (temsys_real_t)0.0 || o_max <= o_min) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    temsys_real_t a1 = (temsys_real_t)0.0;
    temsys_real_t a2 = (temsys_real_t)0.0;
    if (!ctrl_imc_compute_plant_poly(config, tau_p, &a1, &a2)) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    dev->plant_gain[i] = kp;
    dev->plant_time_constant_s[i] = tau_p;
    dev->plant_a1[i] = a1;
    dev->plant_a2[i] = a2;
    dev->control_time_constant_s[i] = tau_c;
    ctrl_imc_recompute_gains(dev, i);
    dev->out_min[i] = o_min;
    dev->out_max[i] = o_max;
    return TEMSYS_OK;
}

static temsys_status_t ctrl_imc_setup_instance(struct ctrl_imc_t *dev,
                                               const ctrl_imc_config_t *config,
                                               temsys_real_t *buf)
{
    bool meas_disabled = true;
    if (!ctrl_imc_validate_global(config, &meas_disabled)) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    dev->dim = config->dim;
    dev->order = config->order;
    dev->sample_period_s = config->sample_period_s;
    dev->max_rate_per_s = config->max_rate_per_s;
    dev->safe_output = config->safe_output;
    dev->meas_min = config->meas_min;
    dev->meas_max = config->meas_max;
    dev->meas_limits_enabled = !meas_disabled;
    dev->stale_sample_limit = config->stale_sample_limit;
    dev->stale_sample_epsilon = config->stale_sample_epsilon;
    dev->auto_safe_on_fault = config->auto_safe_on_fault;

    dev->prev_output             = &buf[0];
    dev->prev_error              = &buf[config->dim];
    dev->prev_error2             = &buf[2u * config->dim];
    dev->prev_du                 = &buf[3u * config->dim];
    dev->prev_measurement        = &buf[4u * config->dim];
    dev->k1                      = &buf[5u * config->dim];
    dev->k2                      = &buf[6u * config->dim];
    dev->k3                      = &buf[7u * config->dim];
    dev->k_du                    = &buf[8u * config->dim];
    dev->plant_gain              = &buf[9u * config->dim];
    dev->plant_time_constant_s   = &buf[10u * config->dim];
    dev->plant_a1                = &buf[11u * config->dim];
    dev->plant_a2                = &buf[12u * config->dim];
    dev->control_time_constant_s = &buf[13u * config->dim];
    dev->stale_count             = &buf[14u * config->dim];
    dev->out_min                 = &buf[15u * config->dim];
    dev->out_max                 = &buf[16u * config->dim];

    const bool scalar_unbounded = (config->out_min_array == NULL &&
                                   config->out_max_array == NULL &&
                                   config->out_min == (temsys_real_t)0.0 &&
                                   config->out_max == (temsys_real_t)0.0);

    for (size_t i = 0; i < config->dim; ++i) {
        const temsys_status_t st = ctrl_imc_setup_channel(dev, config, i, scalar_unbounded);
        if (st != TEMSYS_OK) {
            return st;
        }
    }

    memset(dev->prev_output, 0, sizeof(temsys_real_t) * dev->dim);
    memset(dev->prev_error, 0, sizeof(temsys_real_t) * dev->dim);
    memset(dev->prev_error2, 0, sizeof(temsys_real_t) * dev->dim);
    memset(dev->prev_du, 0, sizeof(temsys_real_t) * dev->dim);
    memset(dev->prev_measurement, 0, sizeof(temsys_real_t) * dev->dim);
    memset(dev->stale_count, 0, sizeof(temsys_real_t) * dev->dim);

    dev->fault_flags = TEMSYS_FAULT_NONE;
    dev->mode = CTRL_IMC_MODE_AUTO;
    dev->is_safe_state = false;
    dev->has_prev_output = false;
    dev->has_prev_measurement = false;
    dev->is_initialized = true;

    return TEMSYS_OK;
}

temsys_status_t ctrl_imc_init(ctrl_imc_storage_t *storage,
                           const ctrl_imc_config_t *config,
                           ctrl_imc_handle_t *ret_imc)
{
    if (storage == NULL || config == NULL || ret_imc == NULL ||
        config->dim == 0u || config->memory_buffer == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    memset(storage, 0, sizeof(*storage));
    /* Cast through (void *) because storage->_align guarantees alignment for struct ctrl_imc_t. */
    struct ctrl_imc_t *dev = storage;
    dev->internal_buffer = NULL;
    dev->owns_struct = false;

    const temsys_status_t status = ctrl_imc_setup_instance(dev, config, config->memory_buffer);
    if (status != TEMSYS_OK) {
        memset(storage, 0, sizeof(*storage));
        return status;
    }

    *ret_imc = dev;
    return TEMSYS_OK;
}

temsys_status_t ctrl_imc_deinit(ctrl_imc_handle_t imc)
{
    if (imc == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!imc->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    imc->is_initialized = false;
    return TEMSYS_OK;
}

#if TEMSYS_ENABLE_DYNAMIC_ALLOC
temsys_status_t ctrl_imc_create(const ctrl_imc_config_t *config, ctrl_imc_handle_t *ret_imc)
{
    if (config == NULL || ret_imc == NULL || config->dim == 0u) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    struct ctrl_imc_t *dev = (struct ctrl_imc_t *)calloc(1u, sizeof(struct ctrl_imc_t));
    if (dev == NULL) {
        return TEMSYS_ERR_NO_MEM;
    }

    temsys_real_t *buf = config->memory_buffer;
    if (buf == NULL) {
        dev->internal_buffer = (temsys_real_t *)calloc(CTRL_IMC_BUFFER_SIZE(config->dim), sizeof(temsys_real_t));
        if (dev->internal_buffer == NULL) {
            free(dev);
            return TEMSYS_ERR_NO_MEM;
        }
        buf = dev->internal_buffer;
    }

    dev->owns_struct = true;
    const temsys_status_t status = ctrl_imc_setup_instance(dev, config, buf);
    if (status != TEMSYS_OK) {
        if (dev->internal_buffer != NULL) {
            free(dev->internal_buffer);
        }
        free(dev);
        return status;
    }

    *ret_imc = dev;
    return TEMSYS_OK;
}

temsys_status_t ctrl_imc_destroy(ctrl_imc_handle_t imc)
{
    if (imc == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!imc->owns_struct) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    if (imc->internal_buffer != NULL) {
        free(imc->internal_buffer);
    }
    imc->is_initialized = false;
    free(imc);
    return TEMSYS_OK;
}
#endif

temsys_status_t ctrl_imc_reset(ctrl_imc_handle_t imc)
{
    if (imc == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!imc->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    memset(imc->prev_output, 0, sizeof(temsys_real_t) * imc->dim);
    memset(imc->prev_error, 0, sizeof(temsys_real_t) * imc->dim);
    memset(imc->prev_error2, 0, sizeof(temsys_real_t) * imc->dim);
    memset(imc->prev_du, 0, sizeof(temsys_real_t) * imc->dim);
    memset(imc->prev_measurement, 0, sizeof(temsys_real_t) * imc->dim);
    memset(imc->stale_count, 0, sizeof(temsys_real_t) * imc->dim);
    imc->fault_flags = TEMSYS_FAULT_NONE;
    imc->mode = CTRL_IMC_MODE_AUTO;
    imc->is_safe_state = false;
    imc->has_prev_output = false;
    imc->has_prev_measurement = false;

    return TEMSYS_OK;
}

temsys_status_t ctrl_imc_set_limits(ctrl_imc_handle_t imc, temsys_real_t out_min, temsys_real_t out_max)
{
    if (imc == NULL || !TEMSYS_ISFINITE(out_min) || !TEMSYS_ISFINITE(out_max) || out_max <= out_min) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!imc->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    for (size_t i = 0; i < imc->dim; ++i) {
        imc->out_min[i] = out_min;
        imc->out_max[i] = out_max;
    }
    return TEMSYS_OK;
}

temsys_status_t ctrl_imc_set_limits_channel(ctrl_imc_handle_t imc, size_t channel,
                                            temsys_real_t out_min, temsys_real_t out_max)
{
    if (imc == NULL || channel >= imc->dim ||
        !TEMSYS_ISFINITE(out_min) || !TEMSYS_ISFINITE(out_max) || out_max <= out_min) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!imc->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    imc->out_min[channel] = out_min;
    imc->out_max[channel] = out_max;
    return TEMSYS_OK;
}

temsys_status_t ctrl_imc_set_control_time_constant(ctrl_imc_handle_t imc, temsys_real_t tau_c)
{
    if (imc == NULL || !TEMSYS_ISFINITE(tau_c) || tau_c <= (temsys_real_t)0.0) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!imc->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    for (size_t i = 0; i < imc->dim; ++i) {
        imc->control_time_constant_s[i] = tau_c;
        ctrl_imc_recompute_gains(imc, i);
    }
    return TEMSYS_OK;
}

temsys_status_t ctrl_imc_set_control_time_constant_channel(ctrl_imc_handle_t imc,
                                                           size_t channel,
                                                           temsys_real_t tau_c)
{
    if (imc == NULL || channel >= imc->dim ||
        !TEMSYS_ISFINITE(tau_c) || tau_c <= (temsys_real_t)0.0) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!imc->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    imc->control_time_constant_s[channel] = tau_c;
    ctrl_imc_recompute_gains(imc, channel);
    return TEMSYS_OK;
}

temsys_status_t ctrl_imc_set_rate_limit(ctrl_imc_handle_t imc, temsys_real_t max_rate_per_s)
{
    if (imc == NULL || !TEMSYS_ISFINITE(max_rate_per_s)) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!imc->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    imc->max_rate_per_s = max_rate_per_s;
    return TEMSYS_OK;
}

temsys_status_t ctrl_imc_set_safe_output(ctrl_imc_handle_t imc, temsys_real_t safe_output)
{
    if (imc == NULL || !TEMSYS_ISFINITE(safe_output)) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!imc->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    imc->safe_output = safe_output;
    return TEMSYS_OK;
}

temsys_status_t ctrl_imc_set_measurement_limits(ctrl_imc_handle_t imc, temsys_real_t meas_min, temsys_real_t meas_max)
{
    if (imc == NULL || !TEMSYS_ISFINITE(meas_min) || !TEMSYS_ISFINITE(meas_max)) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!imc->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    const bool disabled = (meas_min == (temsys_real_t)0.0 && meas_max == (temsys_real_t)0.0);
    if (!disabled && meas_max <= meas_min) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    imc->meas_min = meas_min;
    imc->meas_max = meas_max;
    imc->meas_limits_enabled = !disabled;
    return TEMSYS_OK;
}

temsys_status_t ctrl_imc_set_stale_detection(ctrl_imc_handle_t imc, uint32_t sample_limit, temsys_real_t epsilon)
{
    if (imc == NULL || !TEMSYS_ISFINITE(epsilon) || epsilon < (temsys_real_t)0.0) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!imc->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    imc->stale_sample_limit = sample_limit;
    imc->stale_sample_epsilon = epsilon;
    memset(imc->stale_count, 0, sizeof(temsys_real_t) * imc->dim);
    return TEMSYS_OK;
}

temsys_status_t ctrl_imc_set_mode(ctrl_imc_handle_t imc, ctrl_imc_mode_t mode)
{
    if (imc == NULL || (mode != CTRL_IMC_MODE_AUTO && mode != CTRL_IMC_MODE_MANUAL)) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!imc->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    imc->mode = mode;
    return TEMSYS_OK;
}

temsys_status_t ctrl_imc_get_mode(ctrl_imc_handle_t imc, ctrl_imc_mode_t *out_mode)
{
    if (imc == NULL || out_mode == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!imc->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    *out_mode = imc->mode;
    return TEMSYS_OK;
}

temsys_status_t ctrl_imc_track_output(ctrl_imc_handle_t imc,
                                      const temsys_real_t *manual_outputs,
                                      const temsys_real_t *references,
                                      const temsys_real_t *measurements)
{
    if (imc == NULL || manual_outputs == NULL || references == NULL || measurements == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!imc->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    for (size_t i = 0; i < imc->dim; ++i) {
        if (!TEMSYS_ISFINITE(manual_outputs[i]) || !TEMSYS_ISFINITE(references[i]) ||
            !TEMSYS_ISFINITE(measurements[i])) {
            return TEMSYS_ERR_NON_FINITE;
        }
    }

    for (size_t i = 0; i < imc->dim; ++i) {
        imc->prev_output[i] = TEMSYS_CLAMP(manual_outputs[i], imc->out_min[i], imc->out_max[i]);
        imc->prev_error[i] = references[i] - measurements[i];
        imc->prev_error2[i] = imc->prev_error[i];
        imc->prev_du[i] = (temsys_real_t)0.0;
        imc->prev_measurement[i] = measurements[i];
        imc->stale_count[i] = (temsys_real_t)0.0;
    }

    imc->has_prev_output = true;
    imc->has_prev_measurement = true;
    return TEMSYS_OK;
}

temsys_status_t ctrl_imc_enter_safe_state(ctrl_imc_handle_t imc)
{
    if (imc == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!imc->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    imc->is_safe_state = true;
    imc->fault_flags |= TEMSYS_FAULT_SAFE_STATE;
    memset(imc->prev_error, 0, sizeof(temsys_real_t) * imc->dim);
    temsys_port_notify_fault("ctrl_imc", imc->fault_flags);
    return TEMSYS_OK;
}

temsys_status_t ctrl_imc_clear_safe_state(ctrl_imc_handle_t imc)
{
    if (imc == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!imc->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    imc->is_safe_state = false;
    imc->fault_flags &= ~TEMSYS_FAULT_SAFE_STATE;
    return TEMSYS_OK;
}

temsys_status_t ctrl_imc_clear_fault_flags(ctrl_imc_handle_t imc)
{
    if (imc == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!imc->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    imc->fault_flags = imc->is_safe_state ? TEMSYS_FAULT_SAFE_STATE : TEMSYS_FAULT_NONE;
    return TEMSYS_OK;
}

temsys_status_t ctrl_imc_get_fault_flags(ctrl_imc_handle_t imc, temsys_fault_flags_t *out_flags)
{
    if (imc == NULL || out_flags == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!imc->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    *out_flags = imc->fault_flags;
    return TEMSYS_OK;
}

#if TEMSYS_ENABLE_DIAGNOSTICS
temsys_status_t ctrl_imc_get_last_output(ctrl_imc_handle_t imc, size_t channel, temsys_real_t *out_value)
{
    if (imc == NULL || channel >= imc->dim || out_value == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!imc->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    *out_value = imc->prev_output[channel];
    return TEMSYS_OK;
}

temsys_status_t ctrl_imc_get_last_error(ctrl_imc_handle_t imc, size_t channel, temsys_real_t *out_value)
{
    if (imc == NULL || channel >= imc->dim || out_value == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!imc->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    *out_value = imc->prev_error[channel];
    return TEMSYS_OK;
}

temsys_status_t ctrl_imc_get_gains(ctrl_imc_handle_t imc, size_t channel, temsys_real_t *out_k1, temsys_real_t *out_k2)
{
    if (imc == NULL || channel >= imc->dim || out_k1 == NULL || out_k2 == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!imc->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    *out_k1 = imc->k1[channel];
    *out_k2 = imc->k2[channel];
    return TEMSYS_OK;
}

temsys_status_t ctrl_imc_is_saturated(ctrl_imc_handle_t imc, size_t channel, bool *out_saturated)
{
    if (imc == NULL || channel >= imc->dim || out_saturated == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!imc->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    const temsys_real_t u = imc->prev_output[channel];
    *out_saturated = (u >= imc->out_max[channel]) || (u <= imc->out_min[channel]);
    return TEMSYS_OK;
}
#endif

static void ctrl_imc_emit_safe(struct ctrl_imc_t *imc, temsys_real_t *out_control_signals)
{
    for (size_t i = 0; i < imc->dim; ++i) {
        const temsys_real_t safe = TEMSYS_CLAMP(imc->safe_output, imc->out_min[i], imc->out_max[i]);
        out_control_signals[i] = safe;
        imc->prev_output[i] = safe;
    }
    imc->has_prev_output = true;
}

#if TEMSYS_ENABLE_SAFETY_CHECKS
static temsys_status_t ctrl_imc_check_safety(struct ctrl_imc_t *imc,
                                             const temsys_real_t *references,
                                             const temsys_real_t *measurements,
                                             temsys_real_t *out_control_signals)
{
    for (size_t i = 0; i < imc->dim; ++i) {
        if (!TEMSYS_ISFINITE(references[i]) || !TEMSYS_ISFINITE(measurements[i])) {
            imc->fault_flags |= TEMSYS_FAULT_NON_FINITE_INPUT;
            temsys_port_notify_fault("ctrl_imc", imc->fault_flags);
            ctrl_imc_emit_safe(imc, out_control_signals);
            return TEMSYS_ERR_NON_FINITE;
        }
    }

    if (imc->meas_limits_enabled) {
        for (size_t i = 0; i < imc->dim; ++i) {
            if (measurements[i] < imc->meas_min || measurements[i] > imc->meas_max) {
                imc->fault_flags |= TEMSYS_FAULT_OUT_OF_RANGE;
                if (imc->auto_safe_on_fault) {
                    imc->is_safe_state = true;
                    imc->fault_flags |= TEMSYS_FAULT_SAFE_STATE;
                    memset(imc->prev_error, 0, sizeof(temsys_real_t) * imc->dim);
                }
                temsys_port_notify_fault("ctrl_imc", imc->fault_flags);
                ctrl_imc_emit_safe(imc, out_control_signals);
                return TEMSYS_ERR_FAULT_ACTIVE;
            }
        }
    }

    if (imc->stale_sample_limit > 0u && imc->has_prev_measurement) {
        bool stale_triggered = false;
        for (size_t i = 0; i < imc->dim; ++i) {
            const temsys_real_t diff = TEMSYS_FABS(measurements[i] - imc->prev_measurement[i]);
            if (diff <= imc->stale_sample_epsilon) {
                imc->stale_count[i] += (temsys_real_t)1.0;
                if (imc->stale_count[i] >= (temsys_real_t)imc->stale_sample_limit) {
                    stale_triggered = true;
                }
            } else {
                imc->stale_count[i] = (temsys_real_t)0.0;
            }
        }
        if (stale_triggered) {
            imc->fault_flags |= TEMSYS_FAULT_STALE_SAMPLE;
            if (imc->auto_safe_on_fault) {
                imc->is_safe_state = true;
                imc->fault_flags |= TEMSYS_FAULT_SAFE_STATE;
                memset(imc->prev_error, 0, sizeof(temsys_real_t) * imc->dim);
                temsys_port_notify_fault("ctrl_imc", imc->fault_flags);
                ctrl_imc_emit_safe(imc, out_control_signals);
                return TEMSYS_ERR_FAULT_ACTIVE;
            }
            temsys_port_notify_fault("ctrl_imc", imc->fault_flags);
        }
    }
    return TEMSYS_OK;
}
#endif

static temsys_real_t ctrl_imc_step_channel(struct ctrl_imc_t *imc,
                                           size_t i,
                                           temsys_real_t ref,
                                           temsys_real_t meas,
                                           temsys_real_t max_delta)
{
    const temsys_real_t e = ref - meas;
    temsys_real_t u_raw = (temsys_real_t)0.0;
    if (imc->order == CTRL_IMC_ORDER_FIRST) {
        u_raw = imc->prev_output[i] + (imc->k1[i] * e) + (imc->k2[i] * imc->prev_error[i]);
    } else {
        const temsys_real_t du = (imc->k_du[i] * imc->prev_du[i]) +
                                 (imc->k1[i] * e) +
                                 (imc->k2[i] * imc->prev_error[i]) +
                                 (imc->k3[i] * imc->prev_error2[i]);
        u_raw = imc->prev_output[i] + du;
    }

    temsys_real_t u_sat = u_raw;
    if (u_sat > imc->out_max[i]) {
        u_sat = imc->out_max[i];
        imc->fault_flags |= TEMSYS_FAULT_SATURATED;
    } else if (u_sat < imc->out_min[i]) {
        u_sat = imc->out_min[i];
        imc->fault_flags |= TEMSYS_FAULT_SATURATED;
    }

    if (max_delta > (temsys_real_t)0.0 && imc->has_prev_output) {
        const temsys_real_t delta = u_sat - imc->prev_output[i];
        if (delta > max_delta) {
            u_sat = imc->prev_output[i] + max_delta;
            imc->fault_flags |= TEMSYS_FAULT_RATE_LIMITED;
        } else if (delta < -max_delta) {
            u_sat = imc->prev_output[i] - max_delta;
            imc->fault_flags |= TEMSYS_FAULT_RATE_LIMITED;
        }
    }

    imc->prev_du[i] = u_sat - imc->prev_output[i];
    imc->prev_output[i] = u_sat;
    imc->prev_error2[i] = imc->prev_error[i];
    imc->prev_error[i] = e;
    imc->prev_measurement[i] = meas;
    return u_sat;
}

temsys_status_t ctrl_imc_process(ctrl_imc_handle_t imc,
                              const temsys_real_t *references,
                              const temsys_real_t *measurements,
                              temsys_real_t *out_control_signals)
{
    if (imc == NULL || references == NULL || measurements == NULL || out_control_signals == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!imc->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    if (TEMSYS_UNLIKELY(imc->is_safe_state)) {
        ctrl_imc_emit_safe(imc, out_control_signals);
        return TEMSYS_ERR_FAULT_ACTIVE;
    }

    if (TEMSYS_UNLIKELY(imc->mode == CTRL_IMC_MODE_MANUAL)) {
        for (size_t i = 0; i < imc->dim; ++i) {
            out_control_signals[i] = imc->prev_output[i];
        }
        return TEMSYS_OK;
    }

#if TEMSYS_ENABLE_SAFETY_CHECKS
    const temsys_status_t safety_st = ctrl_imc_check_safety(imc, references, measurements, out_control_signals);
    if (safety_st != TEMSYS_OK) {
        return safety_st;
    }
#endif

    const temsys_real_t max_delta = (imc->max_rate_per_s > (temsys_real_t)0.0)
                                 ? (imc->max_rate_per_s * imc->sample_period_s)
                                 : (temsys_real_t)0.0;

    for (size_t i = 0; i < imc->dim; ++i) {
        out_control_signals[i] = ctrl_imc_step_channel(imc, i, references[i], measurements[i], max_delta);
    }

    imc->has_prev_output = true;
    imc->has_prev_measurement = true;
    return TEMSYS_OK;
}

temsys_status_t ctrl_imc_process_scalar(ctrl_imc_handle_t imc,
                                     temsys_real_t reference,
                                     temsys_real_t measurement,
                                     temsys_real_t *out_control_signal)
{
    if (imc == NULL || imc->dim != 1u) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    return ctrl_imc_process(imc, &reference, &measurement, out_control_signal);
}
