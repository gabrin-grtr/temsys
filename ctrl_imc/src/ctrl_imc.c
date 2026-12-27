/**
 * @file ctrl_imc.c
 * @brief N-dimensional first-order IMC controller implementation.
 */

#include "ctrl_imc.h"
#include "ctrl_imc_priv.h"
#include "temsys_port.h"
#include <string.h>

#if TEMSYS_ENABLE_DYNAMIC_ALLOC
#include <stdlib.h>
#endif

static temsys_status_t ctrl_imc_setup_instance(struct ctrl_imc_t *dev,
                                            const ctrl_imc_config_t *config,
                                            temsys_real_t *buf)
{
    if (!TEMSYS_ISFINITE(config->sample_period_s) || config->sample_period_s <= (temsys_real_t)0.0) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!TEMSYS_ISFINITE(config->max_rate_per_s) || !TEMSYS_ISFINITE(config->safe_output)) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    dev->dim = config->dim;
    dev->sample_period_s = config->sample_period_s;
    dev->max_rate_per_s = config->max_rate_per_s;
    dev->safe_output = config->safe_output;

    dev->prev_output = &buf[0];
    dev->prev_error  = &buf[config->dim];
    dev->k1          = &buf[2u * config->dim];
    dev->k2          = &buf[3u * config->dim];
    dev->out_min     = &buf[4u * config->dim];
    dev->out_max     = &buf[5u * config->dim];

    const bool scalar_unbounded = (config->out_min_array == NULL &&
                                   config->out_max_array == NULL &&
                                   config->out_min == (temsys_real_t)0.0 &&
                                   config->out_max == (temsys_real_t)0.0);

    for (size_t i = 0; i < config->dim; ++i) {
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

        if (!TEMSYS_ISFINITE(kp) || !TEMSYS_ISFINITE(tau_p) || !TEMSYS_ISFINITE(tau_c) ||
            !TEMSYS_ISFINITE(o_min) || !TEMSYS_ISFINITE(o_max) ||
            TEMSYS_FABS(kp) < (temsys_real_t)1e-6 || tau_p <= (temsys_real_t)0.0 ||
            tau_c <= (temsys_real_t)0.0 || o_max <= o_min) {
            return TEMSYS_ERR_INVALID_ARG;
        }

        /* Tustin discretization of C(s) = (tau_p*s + 1) / (tau_c*kp*s):
         * substituting s = (2/dt) * (1 - z^-1)/(1 + z^-1) yields
         * k1 = dt/(2*tau_c*kp) + tau_p/(tau_c*kp) and k2 = dt/(2*tau_c*kp) - tau_p/(tau_c*kp).
         * Guard |kp| >= 1e-6 above prevents division by zero in denom. */
        const temsys_real_t denom = tau_c * kp;
        const temsys_real_t half_dt_term = config->sample_period_s / (denom * (temsys_real_t)2.0);
        const temsys_real_t ratio_term = tau_p / denom;

        dev->k1[i] = half_dt_term + ratio_term;
        dev->k2[i] = half_dt_term - ratio_term;
        dev->out_min[i] = o_min;
        dev->out_max[i] = o_max;
    }

    memset(dev->prev_output, 0, sizeof(temsys_real_t) * dev->dim);
    memset(dev->prev_error, 0, sizeof(temsys_real_t) * dev->dim);

    dev->fault_flags = TEMSYS_FAULT_NONE;
    dev->is_safe_state = false;
    dev->has_prev_output = false;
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
    struct ctrl_imc_t *dev = (struct ctrl_imc_t *)(void *)storage->bytes;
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
    imc->fault_flags = TEMSYS_FAULT_NONE;
    imc->is_safe_state = false;
    imc->has_prev_output = false;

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
        for (size_t i = 0; i < imc->dim; ++i) {
            const temsys_real_t safe = TEMSYS_CLAMP(imc->safe_output, imc->out_min[i], imc->out_max[i]);
            out_control_signals[i] = safe;
            imc->prev_output[i] = safe;
        }
        imc->has_prev_output = true;
        return TEMSYS_ERR_FAULT_ACTIVE;
    }

    /* Reject the entire sample if any input is non-finite so state stays intact. */
    for (size_t i = 0; i < imc->dim; ++i) {
        if (!TEMSYS_ISFINITE(references[i]) || !TEMSYS_ISFINITE(measurements[i])) {
            imc->fault_flags |= TEMSYS_FAULT_NON_FINITE_INPUT;
            temsys_port_notify_fault("ctrl_imc", imc->fault_flags);
            for (size_t j = 0; j < imc->dim; ++j) {
                const temsys_real_t safe = TEMSYS_CLAMP(imc->safe_output, imc->out_min[j], imc->out_max[j]);
                out_control_signals[j] = safe;
                imc->prev_output[j] = safe;
            }
            imc->has_prev_output = true;
            return TEMSYS_ERR_NON_FINITE;
        }
    }

    const temsys_real_t max_delta = (imc->max_rate_per_s > (temsys_real_t)0.0)
                                 ? (imc->max_rate_per_s * imc->sample_period_s)
                                 : (temsys_real_t)0.0;

    for (size_t i = 0; i < imc->dim; ++i) {
        const temsys_real_t e = references[i] - measurements[i];
        /* Use saturated prev_output[i] as u[k-1] so the incremental form does not wind up. */
        const temsys_real_t u_raw = imc->prev_output[i] + (imc->k1[i] * e) + (imc->k2[i] * imc->prev_error[i]);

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

        out_control_signals[i] = u_sat;
        imc->prev_output[i] = u_sat;
        imc->prev_error[i]  = e;
    }

    imc->has_prev_output = true;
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
