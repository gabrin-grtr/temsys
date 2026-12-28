/**
 * @file ctrl_leadlag.c
 * @brief N-dimensional Tustin lead-lag compensator implementation.
 */

#include "ctrl_leadlag.h"
#include "temsys_port.h"
#include <string.h>

struct ctrl_leadlag_t {
    size_t dim;
    temsys_real_t b0;
    temsys_real_t b1;
    temsys_real_t a1;
    temsys_real_t out_min;
    temsys_real_t out_max;
    temsys_real_t *prev_in;
    temsys_real_t *prev_out;
    temsys_fault_flags_t fault_flags;
    bool clamped;
    bool is_initialized;
};

TEMSYS_STATIC_ASSERT(sizeof(ctrl_leadlag_storage_t) >= sizeof(struct ctrl_leadlag_t), ctrl_leadlag_storage_size);

temsys_status_t ctrl_leadlag_init(ctrl_leadlag_storage_t *storage,
                                  const ctrl_leadlag_config_t *config,
                                  ctrl_leadlag_handle_t *ret_ctrl)
{
    if (storage == NULL || config == NULL || ret_ctrl == NULL ||
        config->dim == 0u || config->memory_buffer == NULL ||
        !TEMSYS_ISFINITE(config->sample_period_s) || config->sample_period_s <= (temsys_real_t)0.0 ||
        !TEMSYS_ISFINITE(config->gain) ||
        !TEMSYS_ISFINITE(config->tau_zero_s) || config->tau_zero_s < (temsys_real_t)0.0 ||
        !TEMSYS_ISFINITE(config->tau_pole_s) || config->tau_pole_s < (temsys_real_t)0.0 ||
        !TEMSYS_ISFINITE(config->out_min) || !TEMSYS_ISFINITE(config->out_max)) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    const bool unbounded = (config->out_min == (temsys_real_t)0.0 && config->out_max == (temsys_real_t)0.0);
    if (!unbounded && config->out_max <= config->out_min) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    memset(storage, 0, sizeof(*storage));
    struct ctrl_leadlag_t *dev = (struct ctrl_leadlag_t *)(void *)storage->bytes;
    dev->dim = config->dim;

    const temsys_real_t dt = config->sample_period_s;
    const temsys_real_t denom = dt + ((temsys_real_t)2.0 * config->tau_pole_s);
    dev->b0 = (config->gain * (dt + ((temsys_real_t)2.0 * config->tau_zero_s))) / denom;
    dev->b1 = (config->gain * (dt - ((temsys_real_t)2.0 * config->tau_zero_s))) / denom;
    dev->a1 = (dt - ((temsys_real_t)2.0 * config->tau_pole_s)) / denom;

    dev->out_min = config->out_min;
    dev->out_max = config->out_max;
    dev->clamped = !unbounded;
    dev->prev_in = &config->memory_buffer[0];
    dev->prev_out = &config->memory_buffer[config->dim];
    memset(dev->prev_in, 0, sizeof(temsys_real_t) * dev->dim * 2u);
    dev->fault_flags = TEMSYS_FAULT_NONE;
    dev->is_initialized = true;

    *ret_ctrl = dev;
    return TEMSYS_OK;
}

temsys_status_t ctrl_leadlag_deinit(ctrl_leadlag_handle_t ctrl)
{
    if (ctrl == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!ctrl->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    ctrl->is_initialized = false;
    return TEMSYS_OK;
}

temsys_status_t ctrl_leadlag_reset(ctrl_leadlag_handle_t ctrl)
{
    if (ctrl == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!ctrl->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    memset(ctrl->prev_in, 0, sizeof(temsys_real_t) * ctrl->dim * 2u);
    ctrl->fault_flags = TEMSYS_FAULT_NONE;
    return TEMSYS_OK;
}

temsys_status_t ctrl_leadlag_get_fault_flags(ctrl_leadlag_handle_t ctrl, temsys_fault_flags_t *out_flags)
{
    if (ctrl == NULL || out_flags == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!ctrl->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    *out_flags = ctrl->fault_flags;
    return TEMSYS_OK;
}

temsys_status_t ctrl_leadlag_clear_fault_flags(ctrl_leadlag_handle_t ctrl)
{
    if (ctrl == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!ctrl->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    ctrl->fault_flags = TEMSYS_FAULT_NONE;
    return TEMSYS_OK;
}

temsys_status_t ctrl_leadlag_process(ctrl_leadlag_handle_t ctrl,
                                     const temsys_real_t *inputs,
                                     temsys_real_t *outputs)
{
    if (ctrl == NULL || inputs == NULL || outputs == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!ctrl->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

#if TEMSYS_ENABLE_SAFETY_CHECKS
    for (size_t i = 0u; i < ctrl->dim; ++i) {
        if (!TEMSYS_ISFINITE(inputs[i])) {
            ctrl->fault_flags |= TEMSYS_FAULT_NON_FINITE_INPUT;
            temsys_port_notify_fault("ctrl_leadlag", ctrl->fault_flags);
            return TEMSYS_ERR_NON_FINITE;
        }
    }
#endif

    for (size_t i = 0u; i < ctrl->dim; ++i) {
        temsys_real_t u = (ctrl->b0 * inputs[i]) + (ctrl->b1 * ctrl->prev_in[i]) - (ctrl->a1 * ctrl->prev_out[i]);
        if (ctrl->clamped) {
            if (u > ctrl->out_max) {
                u = ctrl->out_max;
                ctrl->fault_flags |= TEMSYS_FAULT_SATURATED;
            } else if (u < ctrl->out_min) {
                u = ctrl->out_min;
                ctrl->fault_flags |= TEMSYS_FAULT_SATURATED;
            }
        }
        ctrl->prev_in[i] = inputs[i];
        ctrl->prev_out[i] = u;
        outputs[i] = u;
    }
    return TEMSYS_OK;
}

temsys_status_t ctrl_leadlag_process_scalar(ctrl_leadlag_handle_t ctrl,
                                            temsys_real_t input,
                                            temsys_real_t *output)
{
    if (ctrl == NULL || ctrl->dim != 1u) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    return ctrl_leadlag_process(ctrl, &input, output);
}
