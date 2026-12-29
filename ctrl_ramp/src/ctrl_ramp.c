/**
 * @file ctrl_ramp.c
 * @brief Ramp limiter and trapezoidal profiler implementation.
 */

#include "ctrl_ramp.h"
#include "temsys_port.h"
#include <string.h>

#if TEMSYS_ENABLE_DYNAMIC_ALLOC
#include <stdlib.h>
#endif

static temsys_status_t ctrl_ramp_setup(struct ctrl_ramp_t *dev,
                                       const ctrl_ramp_config_t *config,
                                       temsys_real_t *buffer)
{
    if (!TEMSYS_ISFINITE(config->sample_period_s) || config->sample_period_s <= (temsys_real_t)0.0 ||
        !TEMSYS_ISFINITE(config->max_rise_rate_per_s) || config->max_rise_rate_per_s <= (temsys_real_t)0.0 ||
        !TEMSYS_ISFINITE(config->max_fall_rate_per_s) || !TEMSYS_ISFINITE(config->max_accel_per_s2) ||
        !TEMSYS_ISFINITE(config->out_min) || !TEMSYS_ISFINITE(config->out_max)) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    const bool unbounded = (config->out_min == (temsys_real_t)0.0 && config->out_max == (temsys_real_t)0.0);
    if (!unbounded && config->out_max <= config->out_min) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    dev->dim = config->dim;
    dev->dt = config->sample_period_s;
    dev->max_rise_rate = config->max_rise_rate_per_s;
    dev->max_fall_rate = (config->max_fall_rate_per_s > (temsys_real_t)0.0)
                             ? config->max_fall_rate_per_s
                             : config->max_rise_rate_per_s;
    dev->max_accel = config->max_accel_per_s2;
    dev->use_trapezoidal = (config->max_accel_per_s2 > (temsys_real_t)0.0);
    dev->out_min = config->out_min;
    dev->out_max = config->out_max;
    dev->clamped = !unbounded;
    dev->pos = &buffer[0];
    dev->vel = &buffer[config->dim];
    memset(dev->pos, 0, sizeof(temsys_real_t) * dev->dim * 2u);
    dev->fault_flags = TEMSYS_FAULT_NONE;
    dev->is_initialized = true;
    return TEMSYS_OK;
}

temsys_status_t ctrl_ramp_init(ctrl_ramp_storage_t *storage,
                               const ctrl_ramp_config_t *config,
                               ctrl_ramp_handle_t *ret_ramp)
{
    if (storage == NULL || config == NULL || ret_ramp == NULL ||
        config->dim == 0u || config->memory_buffer == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    memset(storage, 0, sizeof(*storage));
    struct ctrl_ramp_t *dev = storage;
    dev->internal_buffer = NULL;
    dev->owns_struct = false;

    const temsys_status_t status = ctrl_ramp_setup(dev, config, config->memory_buffer);
    if (status != TEMSYS_OK) {
        memset(storage, 0, sizeof(*storage));
        return status;
    }

    *ret_ramp = dev;
    return TEMSYS_OK;
}

temsys_status_t ctrl_ramp_deinit(ctrl_ramp_handle_t ramp)
{
    if (ramp == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!ramp->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    ramp->is_initialized = false;
    return TEMSYS_OK;
}

#if TEMSYS_ENABLE_DYNAMIC_ALLOC
temsys_status_t ctrl_ramp_create(const ctrl_ramp_config_t *config, ctrl_ramp_handle_t *ret_ramp)
{
    if (config == NULL || ret_ramp == NULL || config->dim == 0u) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    struct ctrl_ramp_t *dev = (struct ctrl_ramp_t *)calloc(1u, sizeof(struct ctrl_ramp_t));
    if (dev == NULL) {
        return TEMSYS_ERR_NO_MEM;
    }

    temsys_real_t *buffer = config->memory_buffer;
    if (buffer == NULL) {
        dev->internal_buffer = (temsys_real_t *)calloc(CTRL_RAMP_BUFFER_SIZE(config->dim), sizeof(temsys_real_t));
        if (dev->internal_buffer == NULL) {
            free(dev);
            return TEMSYS_ERR_NO_MEM;
        }
        buffer = dev->internal_buffer;
    }

    dev->owns_struct = true;
    const temsys_status_t status = ctrl_ramp_setup(dev, config, buffer);
    if (status != TEMSYS_OK) {
        if (dev->internal_buffer != NULL) {
            free(dev->internal_buffer);
        }
        free(dev);
        return status;
    }

    *ret_ramp = dev;
    return TEMSYS_OK;
}

temsys_status_t ctrl_ramp_destroy(ctrl_ramp_handle_t ramp)
{
    if (ramp == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!ramp->owns_struct) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    ramp->is_initialized = false;
    if (ramp->internal_buffer != NULL) {
        free(ramp->internal_buffer);
    }
    free(ramp);
    return TEMSYS_OK;
}
#endif

temsys_status_t ctrl_ramp_reset(ctrl_ramp_handle_t ramp)
{
    if (ramp == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!ramp->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    memset(ramp->pos, 0, sizeof(temsys_real_t) * ramp->dim * 2u);
    ramp->fault_flags = TEMSYS_FAULT_NONE;
    return TEMSYS_OK;
}

temsys_status_t ctrl_ramp_set_value(ctrl_ramp_handle_t ramp, const temsys_real_t *values)
{
    if (ramp == NULL || values == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!ramp->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    for (size_t i = 0u; i < ramp->dim; ++i) {
        if (!TEMSYS_ISFINITE(values[i])) {
            return TEMSYS_ERR_NON_FINITE;
        }
    }
    for (size_t i = 0u; i < ramp->dim; ++i) {
        ramp->pos[i] = ramp->clamped ? TEMSYS_CLAMP(values[i], ramp->out_min, ramp->out_max) : values[i];
        ramp->vel[i] = (temsys_real_t)0.0;
    }
    return TEMSYS_OK;
}

temsys_status_t ctrl_ramp_get_fault_flags(ctrl_ramp_handle_t ramp, temsys_fault_flags_t *out_flags)
{
    if (ramp == NULL || out_flags == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!ramp->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    *out_flags = ramp->fault_flags;
    return TEMSYS_OK;
}

temsys_status_t ctrl_ramp_clear_fault_flags(ctrl_ramp_handle_t ramp)
{
    if (ramp == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!ramp->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    ramp->fault_flags = TEMSYS_FAULT_NONE;
    return TEMSYS_OK;
}

static void ctrl_ramp_step_linear(struct ctrl_ramp_t *ramp,
                                  const temsys_real_t *targets,
                                  temsys_real_t *outputs)
{
    const temsys_real_t max_up = ramp->max_rise_rate * ramp->dt;
    const temsys_real_t max_dn = ramp->max_fall_rate * ramp->dt;
    for (size_t i = 0u; i < ramp->dim; ++i) {
        temsys_real_t tgt = ramp->clamped
                                ? TEMSYS_CLAMP(targets[i], ramp->out_min, ramp->out_max)
                                : targets[i];
        temsys_real_t delta = tgt - ramp->pos[i];
        if (delta > max_up) {
            delta = max_up;
            ramp->fault_flags |= TEMSYS_FAULT_RATE_LIMITED;
        } else if (delta < -max_dn) {
            delta = -max_dn;
            ramp->fault_flags |= TEMSYS_FAULT_RATE_LIMITED;
        }
        ramp->pos[i] += delta;
        outputs[i] = ramp->pos[i];
    }
}

static void ctrl_ramp_step_trapezoidal(struct ctrl_ramp_t *ramp,
                                       const temsys_real_t *targets,
                                       temsys_real_t *outputs)
{
    const temsys_real_t dt = ramp->dt;
    const temsys_real_t dv_max = ramp->max_accel * dt;
    for (size_t i = 0u; i < ramp->dim; ++i) {
        const temsys_real_t tgt = ramp->clamped
                                      ? TEMSYS_CLAMP(targets[i], ramp->out_min, ramp->out_max)
                                      : targets[i];
        const temsys_real_t err = tgt - ramp->pos[i];
        const temsys_real_t dist = TEMSYS_FABS(err);
        temsys_real_t v_des = (temsys_real_t)0.0;
        if (dist > (temsys_real_t)1e-9) {
            /* Discrete-time braking velocity accounting for one Euler step: d = v^2/(2a) + v*dt/2. */
            const temsys_real_t disc = (dv_max * dv_max) + ((temsys_real_t)8.0 * ramp->max_accel * dist);
            const temsys_real_t v_brake = (temsys_real_t)0.5 * (TEMSYS_SQRT(disc) - dv_max);
            const temsys_real_t v_step = dist / dt;
            const temsys_real_t v_cap = (err > (temsys_real_t)0.0) ? ramp->max_rise_rate : ramp->max_fall_rate;
            const temsys_real_t v_mag = TEMSYS_FMIN(v_cap, TEMSYS_FMIN(v_brake, v_step));
            v_des = (err > (temsys_real_t)0.0) ? v_mag : -v_mag;
        }

        temsys_real_t dv = v_des - ramp->vel[i];
        if (dv > dv_max) {
            dv = dv_max;
            ramp->fault_flags |= TEMSYS_FAULT_RATE_LIMITED;
        } else if (dv < -dv_max) {
            dv = -dv_max;
            ramp->fault_flags |= TEMSYS_FAULT_RATE_LIMITED;
        }

        ramp->vel[i] += dv;
        const temsys_real_t next_pos = ramp->pos[i] + (ramp->vel[i] * dt);
        if ((err > (temsys_real_t)0.0 && next_pos > tgt && ramp->vel[i] <= dv_max) ||
            (err < (temsys_real_t)0.0 && next_pos < tgt && ramp->vel[i] >= -dv_max)) {
            ramp->pos[i] = tgt;
            ramp->vel[i] = (temsys_real_t)0.0;
        } else {
            ramp->pos[i] = next_pos;
        }
        if (ramp->clamped) {
            ramp->pos[i] = TEMSYS_CLAMP(ramp->pos[i], ramp->out_min, ramp->out_max);
        }
        outputs[i] = ramp->pos[i];
    }
}

temsys_status_t ctrl_ramp_process(ctrl_ramp_handle_t ramp,
                                  const temsys_real_t *targets,
                                  temsys_real_t *outputs)
{
    if (ramp == NULL || targets == NULL || outputs == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!ramp->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

#if TEMSYS_ENABLE_SAFETY_CHECKS
    for (size_t i = 0u; i < ramp->dim; ++i) {
        if (!TEMSYS_ISFINITE(targets[i])) {
            ramp->fault_flags |= TEMSYS_FAULT_NON_FINITE_INPUT;
            temsys_port_notify_fault("ctrl_ramp", ramp->fault_flags);
            return TEMSYS_ERR_NON_FINITE;
        }
    }
#endif

    if (!ramp->use_trapezoidal) {
        ctrl_ramp_step_linear(ramp, targets, outputs);
    } else {
        ctrl_ramp_step_trapezoidal(ramp, targets, outputs);
    }
    return TEMSYS_OK;
}

temsys_status_t ctrl_ramp_process_scalar(ctrl_ramp_handle_t ramp,
                                         temsys_real_t target,
                                         temsys_real_t *output)
{
    if (ramp == NULL || ramp->dim != 1u) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    return ctrl_ramp_process(ramp, &target, output);
}
