/**
 * @file ctrl_onoff.c
 * @brief N-dimensional hysteresis controller with dwell timers and safety checks.
 */

#include "ctrl_onoff.h"
#include "temsys_port.h"
#include <string.h>

struct ctrl_onoff_t {
    size_t dim;
    temsys_real_t dt;
    temsys_real_t half_hyst;
    temsys_real_t on_output;
    temsys_real_t off_output;
    temsys_real_t safe_output;
    temsys_real_t min_on_time_s;
    temsys_real_t min_off_time_s;
    temsys_real_t meas_min;
    temsys_real_t meas_max;
    temsys_real_t *is_on;      /* 0.0 or 1.0 per channel */
    temsys_real_t *dwell_time; /* Elapsed time in current state [s] */
    temsys_fault_flags_t fault_flags;
    bool invert;
    bool meas_limits_enabled;
    bool is_safe_state;
    bool is_initialized;
};

TEMSYS_STATIC_ASSERT(sizeof(ctrl_onoff_storage_t) >= sizeof(struct ctrl_onoff_t), ctrl_onoff_storage_size);

temsys_status_t ctrl_onoff_init(ctrl_onoff_storage_t *storage,
                                const ctrl_onoff_config_t *config,
                                ctrl_onoff_handle_t *ret_ctrl)
{
    if (storage == NULL || config == NULL || ret_ctrl == NULL ||
        config->dim == 0u || config->memory_buffer == NULL ||
        !TEMSYS_ISFINITE(config->sample_period_s) || config->sample_period_s <= (temsys_real_t)0.0 ||
        !TEMSYS_ISFINITE(config->hysteresis) || config->hysteresis < (temsys_real_t)0.0 ||
        !TEMSYS_ISFINITE(config->on_output) || !TEMSYS_ISFINITE(config->off_output) ||
        !TEMSYS_ISFINITE(config->safe_output) ||
        !TEMSYS_ISFINITE(config->min_on_time_s) || config->min_on_time_s < (temsys_real_t)0.0 ||
        !TEMSYS_ISFINITE(config->min_off_time_s) || config->min_off_time_s < (temsys_real_t)0.0 ||
        !TEMSYS_ISFINITE(config->meas_min) || !TEMSYS_ISFINITE(config->meas_max)) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    const bool meas_disabled = (config->meas_min == (temsys_real_t)0.0 && config->meas_max == (temsys_real_t)0.0);
    if (!meas_disabled && config->meas_max <= config->meas_min) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    memset(storage, 0, sizeof(*storage));
    struct ctrl_onoff_t *dev = (struct ctrl_onoff_t *)(void *)storage->bytes;
    dev->dim = config->dim;
    dev->dt = config->sample_period_s;
    dev->half_hyst = config->hysteresis * (temsys_real_t)0.5;
    dev->on_output = config->on_output;
    dev->off_output = config->off_output;
    dev->safe_output = config->safe_output;
    dev->min_on_time_s = config->min_on_time_s;
    dev->min_off_time_s = config->min_off_time_s;
    dev->meas_min = config->meas_min;
    dev->meas_max = config->meas_max;
    dev->meas_limits_enabled = !meas_disabled;
    dev->invert = config->invert;
    dev->is_on = &config->memory_buffer[0];
    dev->dwell_time = &config->memory_buffer[config->dim];

    for (size_t i = 0u; i < dev->dim; ++i) {
        dev->is_on[i] = (temsys_real_t)0.0;
        /* Allow immediate initial switching at t = 0. */
        dev->dwell_time[i] = dev->min_off_time_s;
    }
    dev->fault_flags = TEMSYS_FAULT_NONE;
    dev->is_safe_state = false;
    dev->is_initialized = true;

    *ret_ctrl = dev;
    return TEMSYS_OK;
}

temsys_status_t ctrl_onoff_deinit(ctrl_onoff_handle_t ctrl)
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

temsys_status_t ctrl_onoff_reset(ctrl_onoff_handle_t ctrl)
{
    if (ctrl == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!ctrl->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    for (size_t i = 0u; i < ctrl->dim; ++i) {
        ctrl->is_on[i] = (temsys_real_t)0.0;
        ctrl->dwell_time[i] = ctrl->min_off_time_s;
    }
    ctrl->fault_flags = TEMSYS_FAULT_NONE;
    ctrl->is_safe_state = false;
    return TEMSYS_OK;
}

temsys_status_t ctrl_onoff_enter_safe_state(ctrl_onoff_handle_t ctrl)
{
    if (ctrl == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!ctrl->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    ctrl->is_safe_state = true;
    ctrl->fault_flags |= TEMSYS_FAULT_SAFE_STATE;
    temsys_port_notify_fault("ctrl_onoff", ctrl->fault_flags);
    return TEMSYS_OK;
}

temsys_status_t ctrl_onoff_clear_safe_state(ctrl_onoff_handle_t ctrl)
{
    if (ctrl == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!ctrl->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    ctrl->is_safe_state = false;
    ctrl->fault_flags &= ~TEMSYS_FAULT_SAFE_STATE;
    return TEMSYS_OK;
}

temsys_status_t ctrl_onoff_get_fault_flags(ctrl_onoff_handle_t ctrl, temsys_fault_flags_t *out_flags)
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

temsys_status_t ctrl_onoff_clear_fault_flags(ctrl_onoff_handle_t ctrl)
{
    if (ctrl == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!ctrl->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    ctrl->fault_flags = ctrl->is_safe_state ? TEMSYS_FAULT_SAFE_STATE : TEMSYS_FAULT_NONE;
    return TEMSYS_OK;
}

temsys_status_t ctrl_onoff_process(ctrl_onoff_handle_t ctrl,
                                   const temsys_real_t *setpoints,
                                   const temsys_real_t *measurements,
                                   temsys_real_t *out_control_signals)
{
    if (ctrl == NULL || setpoints == NULL || measurements == NULL || out_control_signals == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!ctrl->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    if (TEMSYS_UNLIKELY(ctrl->is_safe_state)) {
        for (size_t i = 0u; i < ctrl->dim; ++i) {
            out_control_signals[i] = ctrl->safe_output;
        }
        return TEMSYS_ERR_FAULT_ACTIVE;
    }

#if TEMSYS_ENABLE_SAFETY_CHECKS
    for (size_t i = 0u; i < ctrl->dim; ++i) {
        if (!TEMSYS_ISFINITE(setpoints[i]) || !TEMSYS_ISFINITE(measurements[i])) {
            ctrl->fault_flags |= TEMSYS_FAULT_NON_FINITE_INPUT;
            temsys_port_notify_fault("ctrl_onoff", ctrl->fault_flags);
            for (size_t j = 0u; j < ctrl->dim; ++j) {
                out_control_signals[j] = ctrl->safe_output;
            }
            return TEMSYS_ERR_NON_FINITE;
        }
    }
    if (ctrl->meas_limits_enabled) {
        for (size_t i = 0u; i < ctrl->dim; ++i) {
            if (measurements[i] < ctrl->meas_min || measurements[i] > ctrl->meas_max) {
                ctrl->fault_flags |= TEMSYS_FAULT_OUT_OF_RANGE;
                temsys_port_notify_fault("ctrl_onoff", ctrl->fault_flags);
                for (size_t j = 0u; j < ctrl->dim; ++j) {
                    out_control_signals[j] = ctrl->safe_output;
                }
                return TEMSYS_ERR_FAULT_ACTIVE;
            }
        }
    }
#endif

    for (size_t i = 0u; i < ctrl->dim; ++i) {
        const bool curr_on = (ctrl->is_on[i] > (temsys_real_t)0.5);
        const temsys_real_t lo = setpoints[i] - ctrl->half_hyst;
        const temsys_real_t hi = setpoints[i] + ctrl->half_hyst;
        bool want_on = curr_on;

        if (!ctrl->invert) {
            if (measurements[i] <= lo) {
                want_on = true;
            } else if (measurements[i] >= hi) {
                want_on = false;
            }
        } else {
            if (measurements[i] >= hi) {
                want_on = true;
            } else if (measurements[i] <= lo) {
                want_on = false;
            }
        }

        if (want_on != curr_on) {
            const temsys_real_t min_dwell = curr_on ? ctrl->min_on_time_s : ctrl->min_off_time_s;
            if (ctrl->dwell_time[i] + (ctrl->dt * (temsys_real_t)1e-4) >= min_dwell) {
                ctrl->is_on[i] = want_on ? (temsys_real_t)1.0 : (temsys_real_t)0.0;
                ctrl->dwell_time[i] = ctrl->dt;
            } else {
                ctrl->dwell_time[i] += ctrl->dt;
            }
        } else {
            ctrl->dwell_time[i] += ctrl->dt;
        }

        out_control_signals[i] = (ctrl->is_on[i] > (temsys_real_t)0.5) ? ctrl->on_output : ctrl->off_output;
    }

    return TEMSYS_OK;
}

temsys_status_t ctrl_onoff_process_scalar(ctrl_onoff_handle_t ctrl,
                                          temsys_real_t setpoint,
                                          temsys_real_t measurement,
                                          temsys_real_t *out_control_signal)
{
    if (ctrl == NULL || ctrl->dim != 1u) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    return ctrl_onoff_process(ctrl, &setpoint, &measurement, out_control_signal);
}
