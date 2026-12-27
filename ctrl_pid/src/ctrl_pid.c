/**
 * @file ctrl_pid.c
 * @brief N-dimensional PID controller implementation.
 */

#include "ctrl_pid.h"
#include "ctrl_pid_priv.h"
#include "temsys_port.h"
#include <string.h>

#if TEMSYS_ENABLE_DYNAMIC_ALLOC
#include <stdlib.h>
#endif

static temsys_status_t ctrl_pid_setup_instance(struct ctrl_pid_t *dev,
                                            const ctrl_pid_config_t *config,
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
    /* Precompute 1/dt once at init so the hot loop avoids floating-point division. */
    dev->inv_sample_period = (temsys_real_t)1.0 / config->sample_period_s;
    dev->max_rate_per_s = config->max_rate_per_s;
    dev->safe_output = config->safe_output;

    /* Partition the single flat caller buffer into contiguous per-channel slices
     * to avoid separate allocations and keep active states cache-local. */
    dev->integral_accum   = &buf[0];
    dev->prev_measurement = &buf[config->dim];
    dev->prev_output      = &buf[2u * config->dim];
    dev->kp               = &buf[3u * config->dim];
    dev->ki               = &buf[4u * config->dim];
    dev->kd               = &buf[5u * config->dim];
    dev->out_min          = &buf[6u * config->dim];
    dev->out_max          = &buf[7u * config->dim];

    const bool scalar_unbounded = (config->out_min_array == NULL &&
                                   config->out_max_array == NULL &&
                                   config->out_min == (temsys_real_t)0.0 &&
                                   config->out_max == (temsys_real_t)0.0);

    for (size_t i = 0; i < config->dim; ++i) {
        const temsys_real_t kp = (config->kp_array != NULL) ? config->kp_array[i] : config->kp;
        const temsys_real_t ki = (config->ki_array != NULL) ? config->ki_array[i] : config->ki;
        const temsys_real_t kd = (config->kd_array != NULL) ? config->kd_array[i] : config->kd;
        const temsys_real_t o_min = scalar_unbounded ? -TEMSYS_REAL_MAX
                                 : ((config->out_min_array != NULL) ? config->out_min_array[i] : config->out_min);
        const temsys_real_t o_max = scalar_unbounded ? TEMSYS_REAL_MAX
                                 : ((config->out_max_array != NULL) ? config->out_max_array[i] : config->out_max);

        if (!TEMSYS_ISFINITE(kp) || !TEMSYS_ISFINITE(ki) || !TEMSYS_ISFINITE(kd) ||
            !TEMSYS_ISFINITE(o_min) || !TEMSYS_ISFINITE(o_max) || (o_max <= o_min)) {
            return TEMSYS_ERR_INVALID_ARG;
        }

        dev->kp[i] = kp;
        dev->ki[i] = ki;
        dev->kd[i] = kd;
        dev->out_min[i] = o_min;
        dev->out_max[i] = o_max;
    }

    memset(dev->integral_accum, 0, sizeof(temsys_real_t) * dev->dim);
    memset(dev->prev_measurement, 0, sizeof(temsys_real_t) * dev->dim);
    memset(dev->prev_output, 0, sizeof(temsys_real_t) * dev->dim);

    dev->fault_flags = TEMSYS_FAULT_NONE;
    dev->is_safe_state = false;
    dev->has_prev_output = false;
    dev->is_initialized = true;

    return TEMSYS_OK;
}

temsys_status_t ctrl_pid_init(ctrl_pid_storage_t *storage,
                           const ctrl_pid_config_t *config,
                           ctrl_pid_handle_t *ret_pid)
{
    if (storage == NULL || config == NULL || ret_pid == NULL ||
        config->dim == 0u || config->memory_buffer == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    memset(storage, 0, sizeof(*storage));
    /* Cast through (void *) because storage->_align guarantees alignment for struct ctrl_pid_t. */
    struct ctrl_pid_t *dev = (struct ctrl_pid_t *)(void *)storage->bytes;
    dev->internal_buffer = NULL;
    dev->owns_struct = false;

    const temsys_status_t status = ctrl_pid_setup_instance(dev, config, config->memory_buffer);
    if (status != TEMSYS_OK) {
        memset(storage, 0, sizeof(*storage));
        return status;
    }

    *ret_pid = dev;
    return TEMSYS_OK;
}

temsys_status_t ctrl_pid_deinit(ctrl_pid_handle_t pid)
{
    if (pid == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!pid->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    pid->is_initialized = false;
    return TEMSYS_OK;
}

#if TEMSYS_ENABLE_DYNAMIC_ALLOC
temsys_status_t ctrl_pid_create(const ctrl_pid_config_t *config, ctrl_pid_handle_t *ret_pid)
{
    if (config == NULL || ret_pid == NULL || config->dim == 0u) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    struct ctrl_pid_t *dev = (struct ctrl_pid_t *)calloc(1u, sizeof(struct ctrl_pid_t));
    if (dev == NULL) {
        return TEMSYS_ERR_NO_MEM;
    }

    temsys_real_t *buf = config->memory_buffer;
    if (buf == NULL) {
        dev->internal_buffer = (temsys_real_t *)calloc(CTRL_PID_BUFFER_SIZE(config->dim), sizeof(temsys_real_t));
        if (dev->internal_buffer == NULL) {
            free(dev);
            return TEMSYS_ERR_NO_MEM;
        }
        buf = dev->internal_buffer;
    }

    dev->owns_struct = true;
    const temsys_status_t status = ctrl_pid_setup_instance(dev, config, buf);
    if (status != TEMSYS_OK) {
        if (dev->internal_buffer != NULL) {
            free(dev->internal_buffer);
        }
        free(dev);
        return status;
    }

    *ret_pid = dev;
    return TEMSYS_OK;
}

temsys_status_t ctrl_pid_destroy(ctrl_pid_handle_t pid)
{
    if (pid == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!pid->owns_struct) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    if (pid->internal_buffer != NULL) {
        free(pid->internal_buffer);
    }
    pid->is_initialized = false;
    free(pid);
    return TEMSYS_OK;
}
#endif

temsys_status_t ctrl_pid_reset(ctrl_pid_handle_t pid)
{
    if (pid == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!pid->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    memset(pid->integral_accum, 0, sizeof(temsys_real_t) * pid->dim);
    memset(pid->prev_measurement, 0, sizeof(temsys_real_t) * pid->dim);
    memset(pid->prev_output, 0, sizeof(temsys_real_t) * pid->dim);
    pid->fault_flags = TEMSYS_FAULT_NONE;
    pid->is_safe_state = false;
    pid->has_prev_output = false;

    return TEMSYS_OK;
}

temsys_status_t ctrl_pid_set_gains(ctrl_pid_handle_t pid, temsys_real_t kp, temsys_real_t ki, temsys_real_t kd)
{
    if (pid == NULL || !TEMSYS_ISFINITE(kp) || !TEMSYS_ISFINITE(ki) || !TEMSYS_ISFINITE(kd)) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!pid->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    for (size_t i = 0; i < pid->dim; ++i) {
        pid->kp[i] = kp;
        pid->ki[i] = ki;
        pid->kd[i] = kd;
    }

    return TEMSYS_OK;
}

temsys_status_t ctrl_pid_set_gains_channel(ctrl_pid_handle_t pid, size_t channel,
                                        temsys_real_t kp, temsys_real_t ki, temsys_real_t kd)
{
    if (pid == NULL || channel >= pid->dim ||
        !TEMSYS_ISFINITE(kp) || !TEMSYS_ISFINITE(ki) || !TEMSYS_ISFINITE(kd)) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!pid->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    pid->kp[channel] = kp;
    pid->ki[channel] = ki;
    pid->kd[channel] = kd;

    return TEMSYS_OK;
}

temsys_status_t ctrl_pid_set_limits(ctrl_pid_handle_t pid, temsys_real_t out_min, temsys_real_t out_max)
{
    if (pid == NULL || !TEMSYS_ISFINITE(out_min) || !TEMSYS_ISFINITE(out_max) || out_max <= out_min) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!pid->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    for (size_t i = 0; i < pid->dim; ++i) {
        pid->out_min[i] = out_min;
        pid->out_max[i] = out_max;
    }

    return TEMSYS_OK;
}

temsys_status_t ctrl_pid_set_limits_channel(ctrl_pid_handle_t pid, size_t channel,
                                         temsys_real_t out_min, temsys_real_t out_max)
{
    if (pid == NULL || channel >= pid->dim ||
        !TEMSYS_ISFINITE(out_min) || !TEMSYS_ISFINITE(out_max) || out_max <= out_min) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!pid->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    pid->out_min[channel] = out_min;
    pid->out_max[channel] = out_max;

    return TEMSYS_OK;
}

temsys_status_t ctrl_pid_set_rate_limit(ctrl_pid_handle_t pid, temsys_real_t max_rate_per_s)
{
    if (pid == NULL || !TEMSYS_ISFINITE(max_rate_per_s)) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!pid->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    pid->max_rate_per_s = max_rate_per_s;
    return TEMSYS_OK;
}

temsys_status_t ctrl_pid_set_safe_output(ctrl_pid_handle_t pid, temsys_real_t safe_output)
{
    if (pid == NULL || !TEMSYS_ISFINITE(safe_output)) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!pid->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    pid->safe_output = safe_output;
    return TEMSYS_OK;
}

temsys_status_t ctrl_pid_enter_safe_state(ctrl_pid_handle_t pid)
{
    if (pid == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!pid->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    pid->is_safe_state = true;
    pid->fault_flags |= TEMSYS_FAULT_SAFE_STATE;
    memset(pid->integral_accum, 0, sizeof(temsys_real_t) * pid->dim);
    temsys_port_notify_fault("ctrl_pid", pid->fault_flags);
    return TEMSYS_OK;
}

temsys_status_t ctrl_pid_clear_safe_state(ctrl_pid_handle_t pid)
{
    if (pid == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!pid->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    pid->is_safe_state = false;
    pid->fault_flags &= ~TEMSYS_FAULT_SAFE_STATE;
    return TEMSYS_OK;
}

temsys_status_t ctrl_pid_clear_fault_flags(ctrl_pid_handle_t pid)
{
    if (pid == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!pid->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    pid->fault_flags = pid->is_safe_state ? TEMSYS_FAULT_SAFE_STATE : TEMSYS_FAULT_NONE;
    return TEMSYS_OK;
}

temsys_status_t ctrl_pid_get_fault_flags(ctrl_pid_handle_t pid, temsys_fault_flags_t *out_flags)
{
    if (pid == NULL || out_flags == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!pid->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    *out_flags = pid->fault_flags;
    return TEMSYS_OK;
}

temsys_status_t ctrl_pid_get_last_output(ctrl_pid_handle_t pid, size_t channel, temsys_real_t *out_value)
{
    if (pid == NULL || channel >= pid->dim || out_value == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!pid->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    *out_value = pid->prev_output[channel];
    return TEMSYS_OK;
}

temsys_status_t ctrl_pid_get_integral(ctrl_pid_handle_t pid, size_t channel, temsys_real_t *out_value)
{
    if (pid == NULL || channel >= pid->dim || out_value == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!pid->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    *out_value = pid->integral_accum[channel];
    return TEMSYS_OK;
}

temsys_status_t ctrl_pid_is_saturated(ctrl_pid_handle_t pid, size_t channel, bool *out_saturated)
{
    if (pid == NULL || channel >= pid->dim || out_saturated == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!pid->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    const temsys_real_t u = pid->prev_output[channel];
    *out_saturated = (u >= pid->out_max[channel]) || (u <= pid->out_min[channel]);
    return TEMSYS_OK;
}

temsys_status_t ctrl_pid_process(ctrl_pid_handle_t pid,
                              const temsys_real_t *setpoints,
                              const temsys_real_t *measurements,
                              const temsys_real_t *feedforwards,
                              const temsys_real_t *observer_derivatives,
                              temsys_real_t *out_control_signals)
{
    if (pid == NULL || setpoints == NULL || measurements == NULL || out_control_signals == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!pid->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    if (TEMSYS_UNLIKELY(pid->is_safe_state)) {
        for (size_t i = 0; i < pid->dim; ++i) {
            const temsys_real_t safe = TEMSYS_CLAMP(pid->safe_output, pid->out_min[i], pid->out_max[i]);
            out_control_signals[i] = safe;
            pid->prev_output[i] = safe;
        }
        pid->has_prev_output = true;
        return TEMSYS_ERR_FAULT_ACTIVE;
    }

    /* Reject the entire sample if any input is non-finite so state stays intact. */
    for (size_t i = 0; i < pid->dim; ++i) {
        if (!TEMSYS_ISFINITE(setpoints[i]) || !TEMSYS_ISFINITE(measurements[i]) ||
            (feedforwards != NULL && !TEMSYS_ISFINITE(feedforwards[i])) ||
            (observer_derivatives != NULL && !TEMSYS_ISFINITE(observer_derivatives[i]))) {
            pid->fault_flags |= TEMSYS_FAULT_NON_FINITE_INPUT;
            temsys_port_notify_fault("ctrl_pid", pid->fault_flags);
            for (size_t j = 0; j < pid->dim; ++j) {
                const temsys_real_t safe = TEMSYS_CLAMP(pid->safe_output, pid->out_min[j], pid->out_max[j]);
                out_control_signals[j] = safe;
                pid->prev_output[j] = safe;
            }
            pid->has_prev_output = true;
            return TEMSYS_ERR_NON_FINITE;
        }
    }

    const temsys_real_t max_delta = (pid->max_rate_per_s > (temsys_real_t)0.0)
                                 ? (pid->max_rate_per_s * pid->sample_period_s)
                                 : (temsys_real_t)0.0;

    for (size_t i = 0; i < pid->dim; ++i) {
        const temsys_real_t r = setpoints[i];
        const temsys_real_t y = measurements[i];
        const temsys_real_t e = r - y;

        const temsys_real_t p_term = pid->kp[i] * e;

        /* Derivative on measurement avoids derivative kick on setpoint steps. */
        temsys_real_t d_term = (temsys_real_t)0.0;
        if (observer_derivatives != NULL) {
            d_term = -pid->kd[i] * observer_derivatives[i];
        } else {
            const temsys_real_t dy = (y - pid->prev_measurement[i]) * pid->inv_sample_period;
            d_term = -pid->kd[i] * dy;
        }

        const temsys_real_t ff_term = (feedforwards != NULL) ? feedforwards[i] : (temsys_real_t)0.0;
        const temsys_real_t u_unsat = p_term + pid->integral_accum[i] + d_term + ff_term;

        temsys_real_t u_sat = u_unsat;
        if (u_sat > pid->out_max[i]) {
            u_sat = pid->out_max[i];
            pid->fault_flags |= TEMSYS_FAULT_SATURATED;
        } else if (u_sat < pid->out_min[i]) {
            u_sat = pid->out_min[i];
            pid->fault_flags |= TEMSYS_FAULT_SATURATED;
        }

        if (max_delta > (temsys_real_t)0.0 && pid->has_prev_output) {
            const temsys_real_t delta = u_sat - pid->prev_output[i];
            if (delta > max_delta) {
                u_sat = pid->prev_output[i] + max_delta;
                pid->fault_flags |= TEMSYS_FAULT_RATE_LIMITED;
            } else if (delta < -max_delta) {
                u_sat = pid->prev_output[i] - max_delta;
                pid->fault_flags |= TEMSYS_FAULT_RATE_LIMITED;
            }
        }

        /* Pause integration when saturated in the same direction as the error. */
        bool allow_integration = true;
        if (u_unsat > pid->out_max[i] && e > (temsys_real_t)0.0) {
            allow_integration = false;
        } else if (u_unsat < pid->out_min[i] && e < (temsys_real_t)0.0) {
            allow_integration = false;
        }

        if (allow_integration) {
            pid->integral_accum[i] += pid->ki[i] * e * pid->sample_period_s;
        }

        out_control_signals[i] = u_sat;
        pid->prev_output[i] = u_sat;
        pid->prev_measurement[i] = y;
    }

    pid->has_prev_output = true;
    return TEMSYS_OK;
}

temsys_status_t ctrl_pid_process_scalar(ctrl_pid_handle_t pid,
                                     temsys_real_t setpoint,
                                     temsys_real_t measurement,
                                     temsys_real_t feedforward,
                                     const temsys_real_t *observer_derivative,
                                     temsys_real_t *out_control_signal)
{
    if (pid == NULL || pid->dim != 1u) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    return ctrl_pid_process(pid,
                            &setpoint,
                            &measurement,
                            &feedforward,
                            observer_derivative,
                            out_control_signal);
}
