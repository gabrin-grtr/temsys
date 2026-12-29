/**
 * @file ctrl_pid.c
 * @brief PID controller implementation.
 */

#include "ctrl_pid.h"
#include "temsys_port.h"
#include <string.h>

#if TEMSYS_ENABLE_DYNAMIC_ALLOC
#include <stdlib.h>
#endif

static bool ctrl_pid_validate_global(const ctrl_pid_config_t *config,
                                     bool *out_integral_disabled,
                                     bool *out_meas_disabled)
{
    if (!TEMSYS_ISFINITE(config->sample_period_s) || config->sample_period_s <= (temsys_real_t)0.0 ||
        !TEMSYS_ISFINITE(config->max_rate_per_s) || !TEMSYS_ISFINITE(config->safe_output)) {
        return false;
    }
    if (!TEMSYS_ISFINITE(config->integral_min) || !TEMSYS_ISFINITE(config->integral_max) ||
        !TEMSYS_ISFINITE(config->meas_min) || !TEMSYS_ISFINITE(config->meas_max) ||
        !TEMSYS_ISFINITE(config->stale_sample_epsilon) || config->stale_sample_epsilon < (temsys_real_t)0.0) {
        return false;
    }

    const bool integral_disabled = (config->integral_min == (temsys_real_t)0.0 &&
                                    config->integral_max == (temsys_real_t)0.0);
    const bool meas_disabled = (config->meas_min == (temsys_real_t)0.0 &&
                                config->meas_max == (temsys_real_t)0.0);
    if ((!integral_disabled && config->integral_max <= config->integral_min) ||
        (!meas_disabled && config->meas_max <= config->meas_min)) {
        return false;
    }

    *out_integral_disabled = integral_disabled;
    *out_meas_disabled = meas_disabled;
    return true;
}

static temsys_status_t ctrl_pid_setup_channel(struct ctrl_pid_t *dev,
                                              const ctrl_pid_config_t *config,
                                              size_t i,
                                              bool scalar_unbounded)
{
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
    return TEMSYS_OK;
}

static temsys_status_t ctrl_pid_setup_instance(struct ctrl_pid_t *dev,
                                               const ctrl_pid_config_t *config,
                                               temsys_real_t *buf)
{
    bool integral_disabled = true;
    bool meas_disabled = true;
    if (!ctrl_pid_validate_global(config, &integral_disabled, &meas_disabled)) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    dev->dim = config->dim;
    dev->sample_period_s = config->sample_period_s;
    /* Precompute 1/dt once at init so the hot loop avoids floating-point division. */
    dev->inv_sample_period = (temsys_real_t)1.0 / config->sample_period_s;
    dev->max_rate_per_s = config->max_rate_per_s;
    dev->safe_output = config->safe_output;
    dev->integral_min = config->integral_min;
    dev->integral_max = config->integral_max;
    dev->integral_clamped = !integral_disabled;
    dev->meas_min = config->meas_min;
    dev->meas_max = config->meas_max;
    dev->meas_limits_enabled = !meas_disabled;
    dev->stale_sample_limit = config->stale_sample_limit;
    dev->stale_sample_epsilon = config->stale_sample_epsilon;
    dev->auto_safe_on_fault = config->auto_safe_on_fault;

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
    dev->stale_count      = &buf[8u * config->dim];

    const bool scalar_unbounded = (config->out_min_array == NULL &&
                                   config->out_max_array == NULL &&
                                   config->out_min == (temsys_real_t)0.0 &&
                                   config->out_max == (temsys_real_t)0.0);

    for (size_t i = 0; i < config->dim; ++i) {
        const temsys_status_t st = ctrl_pid_setup_channel(dev, config, i, scalar_unbounded);
        if (st != TEMSYS_OK) {
            return st;
        }
    }

    memset(dev->integral_accum, 0, sizeof(temsys_real_t) * dev->dim);
    memset(dev->prev_measurement, 0, sizeof(temsys_real_t) * dev->dim);
    memset(dev->prev_output, 0, sizeof(temsys_real_t) * dev->dim);
    memset(dev->stale_count, 0, sizeof(temsys_real_t) * dev->dim);

    dev->fault_flags = TEMSYS_FAULT_NONE;
    dev->mode = CTRL_PID_MODE_AUTO;
    dev->is_safe_state = false;
    dev->has_prev_output = false;
    dev->has_prev_measurement = false;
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
    struct ctrl_pid_t *dev = storage;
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
    memset(pid->stale_count, 0, sizeof(temsys_real_t) * pid->dim);
    pid->fault_flags = TEMSYS_FAULT_NONE;
    pid->mode = CTRL_PID_MODE_AUTO;
    pid->is_safe_state = false;
    pid->has_prev_output = false;
    pid->has_prev_measurement = false;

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

temsys_status_t ctrl_pid_set_integral_limits(ctrl_pid_handle_t pid, temsys_real_t integral_min, temsys_real_t integral_max)
{
    if (pid == NULL || !TEMSYS_ISFINITE(integral_min) || !TEMSYS_ISFINITE(integral_max)) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!pid->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    const bool disabled = (integral_min == (temsys_real_t)0.0 && integral_max == (temsys_real_t)0.0);
    if (!disabled && integral_max <= integral_min) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    pid->integral_min = integral_min;
    pid->integral_max = integral_max;
    pid->integral_clamped = !disabled;
    if (pid->integral_clamped) {
        for (size_t i = 0; i < pid->dim; ++i) {
            pid->integral_accum[i] = TEMSYS_CLAMP(pid->integral_accum[i], integral_min, integral_max);
        }
    }
    return TEMSYS_OK;
}

temsys_status_t ctrl_pid_set_measurement_limits(ctrl_pid_handle_t pid, temsys_real_t meas_min, temsys_real_t meas_max)
{
    if (pid == NULL || !TEMSYS_ISFINITE(meas_min) || !TEMSYS_ISFINITE(meas_max)) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!pid->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    const bool disabled = (meas_min == (temsys_real_t)0.0 && meas_max == (temsys_real_t)0.0);
    if (!disabled && meas_max <= meas_min) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    pid->meas_min = meas_min;
    pid->meas_max = meas_max;
    pid->meas_limits_enabled = !disabled;
    return TEMSYS_OK;
}

temsys_status_t ctrl_pid_set_stale_detection(ctrl_pid_handle_t pid, uint32_t sample_limit, temsys_real_t epsilon)
{
    if (pid == NULL || !TEMSYS_ISFINITE(epsilon) || epsilon < (temsys_real_t)0.0) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!pid->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    pid->stale_sample_limit = sample_limit;
    pid->stale_sample_epsilon = epsilon;
    memset(pid->stale_count, 0, sizeof(temsys_real_t) * pid->dim);
    return TEMSYS_OK;
}

temsys_status_t ctrl_pid_set_mode(ctrl_pid_handle_t pid, ctrl_pid_mode_t mode)
{
    if (pid == NULL || (mode != CTRL_PID_MODE_AUTO && mode != CTRL_PID_MODE_MANUAL)) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!pid->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    pid->mode = mode;
    return TEMSYS_OK;
}

temsys_status_t ctrl_pid_get_mode(ctrl_pid_handle_t pid, ctrl_pid_mode_t *out_mode)
{
    if (pid == NULL || out_mode == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!pid->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    *out_mode = pid->mode;
    return TEMSYS_OK;
}

temsys_status_t ctrl_pid_track_output(ctrl_pid_handle_t pid,
                                      const temsys_real_t *manual_outputs,
                                      const temsys_real_t *setpoints,
                                      const temsys_real_t *measurements)
{
    if (pid == NULL || manual_outputs == NULL || setpoints == NULL || measurements == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!pid->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    for (size_t i = 0; i < pid->dim; ++i) {
        if (!TEMSYS_ISFINITE(manual_outputs[i]) || !TEMSYS_ISFINITE(setpoints[i]) ||
            !TEMSYS_ISFINITE(measurements[i])) {
            return TEMSYS_ERR_NON_FINITE;
        }
    }

    for (size_t i = 0; i < pid->dim; ++i) {
        const temsys_real_t u_clamped = TEMSYS_CLAMP(manual_outputs[i], pid->out_min[i], pid->out_max[i]);
        const temsys_real_t e = setpoints[i] - measurements[i];
        temsys_real_t i_track = u_clamped - (pid->kp[i] * e);
        if (pid->integral_clamped) {
            i_track = TEMSYS_CLAMP(i_track, pid->integral_min, pid->integral_max);
        }

        pid->integral_accum[i] = i_track;
        pid->prev_output[i] = u_clamped;
        pid->prev_measurement[i] = measurements[i];
        pid->stale_count[i] = (temsys_real_t)0.0;
    }

    pid->has_prev_output = true;
    pid->has_prev_measurement = true;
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

#if TEMSYS_ENABLE_DIAGNOSTICS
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
#endif

static void ctrl_pid_emit_safe(struct ctrl_pid_t *pid, temsys_real_t *out_control_signals)
{
    for (size_t i = 0; i < pid->dim; ++i) {
        const temsys_real_t safe = TEMSYS_CLAMP(pid->safe_output, pid->out_min[i], pid->out_max[i]);
        out_control_signals[i] = safe;
        pid->prev_output[i] = safe;
    }
    pid->has_prev_output = true;
}

#if TEMSYS_ENABLE_SAFETY_CHECKS
static temsys_status_t ctrl_pid_check_safety(struct ctrl_pid_t *pid,
                                             const temsys_real_t *setpoints,
                                             const temsys_real_t *measurements,
                                             const temsys_real_t *feedforwards,
                                             const temsys_real_t *observer_derivatives,
                                             temsys_real_t *out_control_signals)
{
    for (size_t i = 0; i < pid->dim; ++i) {
        if (!TEMSYS_ISFINITE(setpoints[i]) || !TEMSYS_ISFINITE(measurements[i]) ||
            (feedforwards != NULL && !TEMSYS_ISFINITE(feedforwards[i])) ||
            (observer_derivatives != NULL && !TEMSYS_ISFINITE(observer_derivatives[i]))) {
            pid->fault_flags |= TEMSYS_FAULT_NON_FINITE_INPUT;
            temsys_port_notify_fault("ctrl_pid", pid->fault_flags);
            ctrl_pid_emit_safe(pid, out_control_signals);
            return TEMSYS_ERR_NON_FINITE;
        }
    }

    if (pid->meas_limits_enabled) {
        for (size_t i = 0; i < pid->dim; ++i) {
            if (measurements[i] < pid->meas_min || measurements[i] > pid->meas_max) {
                pid->fault_flags |= TEMSYS_FAULT_OUT_OF_RANGE;
                if (pid->auto_safe_on_fault) {
                    pid->is_safe_state = true;
                    pid->fault_flags |= TEMSYS_FAULT_SAFE_STATE;
                    memset(pid->integral_accum, 0, sizeof(temsys_real_t) * pid->dim);
                }
                temsys_port_notify_fault("ctrl_pid", pid->fault_flags);
                ctrl_pid_emit_safe(pid, out_control_signals);
                return TEMSYS_ERR_FAULT_ACTIVE;
            }
        }
    }

    if (pid->stale_sample_limit > 0u && pid->has_prev_measurement) {
        bool stale_triggered = false;
        for (size_t i = 0; i < pid->dim; ++i) {
            const temsys_real_t diff = TEMSYS_FABS(measurements[i] - pid->prev_measurement[i]);
            if (diff <= pid->stale_sample_epsilon) {
                pid->stale_count[i] += (temsys_real_t)1.0;
                if (pid->stale_count[i] >= (temsys_real_t)pid->stale_sample_limit) {
                    stale_triggered = true;
                }
            } else {
                pid->stale_count[i] = (temsys_real_t)0.0;
            }
        }
        if (stale_triggered) {
            pid->fault_flags |= TEMSYS_FAULT_STALE_SAMPLE;
            if (pid->auto_safe_on_fault) {
                pid->is_safe_state = true;
                pid->fault_flags |= TEMSYS_FAULT_SAFE_STATE;
                memset(pid->integral_accum, 0, sizeof(temsys_real_t) * pid->dim);
                temsys_port_notify_fault("ctrl_pid", pid->fault_flags);
                ctrl_pid_emit_safe(pid, out_control_signals);
                return TEMSYS_ERR_FAULT_ACTIVE;
            }
            temsys_port_notify_fault("ctrl_pid", pid->fault_flags);
        }
    }
    return TEMSYS_OK;
}
#endif

static temsys_real_t ctrl_pid_step_channel(struct ctrl_pid_t *pid,
                                           size_t i,
                                           temsys_real_t r,
                                           temsys_real_t y,
                                           temsys_real_t ff_term,
                                           const temsys_real_t *observer_derivatives,
                                           temsys_real_t max_delta)
{
    const temsys_real_t e = r - y;
    const temsys_real_t p_term = pid->kp[i] * e;
    const temsys_real_t dy = (observer_derivatives != NULL)
                                 ? observer_derivatives[i]
                                 : ((y - pid->prev_measurement[i]) * pid->inv_sample_period);
    const temsys_real_t d_term = -pid->kd[i] * dy;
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

    const bool blocked_hi = (u_unsat > pid->out_max[i]) && (e > (temsys_real_t)0.0);
    const bool blocked_lo = (u_unsat < pid->out_min[i]) && (e < (temsys_real_t)0.0);
    if (!blocked_hi && !blocked_lo) {
        pid->integral_accum[i] += pid->ki[i] * e * pid->sample_period_s;
        if (pid->integral_clamped) {
            pid->integral_accum[i] = TEMSYS_CLAMP(pid->integral_accum[i],
                                                  pid->integral_min,
                                                  pid->integral_max);
        }
    }

    pid->prev_output[i] = u_sat;
    pid->prev_measurement[i] = y;
    return u_sat;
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
        ctrl_pid_emit_safe(pid, out_control_signals);
        return TEMSYS_ERR_FAULT_ACTIVE;
    }

    if (TEMSYS_UNLIKELY(pid->mode == CTRL_PID_MODE_MANUAL)) {
        for (size_t i = 0; i < pid->dim; ++i) {
            out_control_signals[i] = pid->prev_output[i];
        }
        return TEMSYS_OK;
    }

#if TEMSYS_ENABLE_SAFETY_CHECKS
    const temsys_status_t safety_st = ctrl_pid_check_safety(
        pid, setpoints, measurements, feedforwards, observer_derivatives, out_control_signals);
    if (safety_st != TEMSYS_OK) {
        return safety_st;
    }
#endif

    const temsys_real_t max_delta = (pid->max_rate_per_s > (temsys_real_t)0.0)
                                 ? (pid->max_rate_per_s * pid->sample_period_s)
                                 : (temsys_real_t)0.0;

    for (size_t i = 0; i < pid->dim; ++i) {
        const temsys_real_t ff_term = (feedforwards != NULL) ? feedforwards[i] : (temsys_real_t)0.0;
        out_control_signals[i] = ctrl_pid_step_channel(
            pid, i, setpoints[i], measurements[i], ff_term, observer_derivatives, max_delta);
    }

    pid->has_prev_output = true;
    pid->has_prev_measurement = true;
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
