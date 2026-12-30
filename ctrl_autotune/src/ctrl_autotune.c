/**
 * @file ctrl_autotune.c
 * @brief Relay and FOPDT step-response autotuner implementation.
 */

#include "ctrl_autotune.h"
#include "temsys_port.h"
#include <string.h>

#if TEMSYS_ENABLE_DYNAMIC_ALLOC
#include <stdlib.h>
#endif

static temsys_real_t clamp_output(const struct ctrl_autotune_t *dev, temsys_real_t u)
{
    if (!dev->out_clamped) {
        return u;
    }
    if (u > dev->out_max) {
        return dev->out_max;
    }
    if (u < dev->out_min) {
        return dev->out_min;
    }
    return u;
}

static void ctrl_autotune_clear_runtime(struct ctrl_autotune_t *dev)
{
    dev->state = CTRL_AUTOTUNE_STATE_IDLE;
    dev->fault_flags = TEMSYS_FAULT_NONE;
    memset(&dev->result, 0, sizeof(dev->result));

    dev->elapsed_s = (temsys_real_t)0.0;
    dev->filtered_y = (temsys_real_t)0.0;
    dev->has_filtered_y = false;

    dev->relay_high = true;
    dev->relay_started = false;
    dev->cycles_seen = 0u;
    dev->cycle_t_high = (temsys_real_t)0.0;
    dev->cycle_t_low = (temsys_real_t)0.0;
    dev->cycle_y_max = (temsys_real_t)0.0;
    dev->cycle_y_min = (temsys_real_t)0.0;
    dev->sum_amp = (temsys_real_t)0.0;
    dev->sum_period = (temsys_real_t)0.0;
    dev->sum_t_high = (temsys_real_t)0.0;
    dev->sum_t_low = (temsys_real_t)0.0;

    dev->step_started = false;
    dev->step_y0 = (temsys_real_t)0.0;
    dev->step_du = (temsys_real_t)0.0;
    dev->step_ref_y = (temsys_real_t)0.0;
    dev->step_hold_s = (temsys_real_t)0.0;
    dev->step_sample_idx = 0u;
    dev->hist_stride = 1u;
    dev->hist_count = 0u;
    memset(dev->hist_t, 0, sizeof(dev->hist_t));
    memset(dev->hist_y, 0, sizeof(dev->hist_y));
}

static bool ctrl_autotune_validate_modes(const ctrl_autotune_config_t *config)
{
    const bool valid_method = (config->method == CTRL_AUTOTUNE_METHOD_RELAY ||
                               config->method == CTRL_AUTOTUNE_METHOD_STEP_FOPDT);
    const bool valid_rule = (config->rule == CTRL_AUTOTUNE_RULE_IMC_LAMBDA ||
                             config->rule == CTRL_AUTOTUNE_RULE_TYREUS_LUYBEN ||
                             config->rule == CTRL_AUTOTUNE_RULE_ZN_PI ||
                             config->rule == CTRL_AUTOTUNE_RULE_ZN_PID);
    return valid_method && valid_rule;
}

static bool ctrl_autotune_validate_scalars(const ctrl_autotune_config_t *config)
{
    if (!TEMSYS_ISFINITE(config->sample_period_s) || config->sample_period_s <= (temsys_real_t)0.0 ||
        !TEMSYS_ISFINITE(config->setpoint) || !TEMSYS_ISFINITE(config->bias_output) ||
        !TEMSYS_ISFINITE(config->output_step) || config->output_step <= (temsys_real_t)0.0 ||
        !TEMSYS_ISFINITE(config->hysteresis) || config->hysteresis < (temsys_real_t)0.0 ||
        !TEMSYS_ISFINITE(config->filter_tau_s) || config->filter_tau_s < (temsys_real_t)0.0 ||
        !TEMSYS_ISFINITE(config->safe_output)) {
        return false;
    }
    if (!TEMSYS_ISFINITE(config->out_min) || !TEMSYS_ISFINITE(config->out_max) ||
        !TEMSYS_ISFINITE(config->meas_min) || !TEMSYS_ISFINITE(config->meas_max) ||
        !TEMSYS_ISFINITE(config->timeout_s) || config->timeout_s <= (temsys_real_t)0.0 ||
        !TEMSYS_ISFINITE(config->closed_loop_tau_s) || config->closed_loop_tau_s < (temsys_real_t)0.0 ||
        !TEMSYS_ISFINITE(config->settle_band_ratio) || config->settle_band_ratio < (temsys_real_t)0.0 ||
        !TEMSYS_ISFINITE(config->settle_hold_s) || config->settle_hold_s < (temsys_real_t)0.0) {
        return false;
    }
    return true;
}

static temsys_status_t ctrl_autotune_setup(struct ctrl_autotune_t *dev,
                                           const ctrl_autotune_config_t *config)
{
    if (!ctrl_autotune_validate_modes(config) || !ctrl_autotune_validate_scalars(config)) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    const bool out_disabled = (config->out_min == (temsys_real_t)0.0 && config->out_max == (temsys_real_t)0.0);
    const bool meas_disabled = (config->meas_min == (temsys_real_t)0.0 && config->meas_max == (temsys_real_t)0.0);
    if ((!out_disabled && config->out_max <= config->out_min) ||
        (!meas_disabled && config->meas_max <= config->meas_min)) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    dev->method = config->method;
    dev->rule = config->rule;
    dev->dt = config->sample_period_s;
    dev->setpoint = config->setpoint;
    dev->bias_output = config->bias_output;
    dev->output_step = config->output_step;
    dev->half_hyst = config->hysteresis * (temsys_real_t)0.5;
    dev->filter_tau_s = config->filter_tau_s;
    dev->filter_alpha = (config->filter_tau_s > (temsys_real_t)0.0)
                            ? (dev->dt / (config->filter_tau_s + dev->dt))
                            : (temsys_real_t)1.0;
    dev->safe_output = config->safe_output;
    dev->out_min = config->out_min;
    dev->out_max = config->out_max;
    dev->out_clamped = !out_disabled;
    dev->meas_min = config->meas_min;
    dev->meas_max = config->meas_max;
    dev->meas_limits_enabled = !meas_disabled;
    dev->timeout_s = config->timeout_s;
    dev->closed_loop_tau_s = config->closed_loop_tau_s;
    dev->settle_band_ratio = (config->settle_band_ratio > (temsys_real_t)0.0)
                                 ? config->settle_band_ratio
                                 : (temsys_real_t)0.01;
    dev->settle_hold_s = (config->settle_hold_s > (temsys_real_t)0.0)
                             ? config->settle_hold_s
                             : ((temsys_real_t)10.0 * dev->dt);
    dev->min_cycles = (config->min_cycles > 0u) ? config->min_cycles : 4u;

    dev->u_high = clamp_output(dev, dev->bias_output + dev->output_step);
    dev->u_low = clamp_output(dev, dev->bias_output - dev->output_step);
    const temsys_real_t u_ref = (dev->method == CTRL_AUTOTUNE_METHOD_RELAY)
                                    ? dev->u_low
                                    : clamp_output(dev, dev->bias_output);
    if (TEMSYS_FABS(dev->u_high - u_ref) < (temsys_real_t)1e-9) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    ctrl_autotune_clear_runtime(dev);
    dev->is_initialized = true;
    return TEMSYS_OK;
}

static void record_step_sample(struct ctrl_autotune_t *dev, temsys_real_t t_s, temsys_real_t y)
{
    if ((dev->step_sample_idx % dev->hist_stride) == 0u) {
        if (dev->hist_count >= CTRL_AUTOTUNE_HISTORY_CAP) {
            /* Keep even indices and double stride to preserve full span in static storage. */
            size_t dst = 0u;
            for (size_t i = 0u; i < CTRL_AUTOTUNE_HISTORY_CAP; i += 2u) {
                dev->hist_t[dst] = dev->hist_t[i];
                dev->hist_y[dst] = dev->hist_y[i];
                ++dst;
            }
            dev->hist_count = dst;
            dev->hist_stride *= 2u;
        }
        dev->hist_t[dev->hist_count] = t_s;
        dev->hist_y[dev->hist_count] = y;
        dev->hist_count++;
    }
    dev->step_sample_idx++;
}

static temsys_real_t interpolate_crossing_time(const struct ctrl_autotune_t *dev,
                                               temsys_real_t target_y,
                                               bool positive_step)
{
    for (size_t i = 1u; i < dev->hist_count; ++i) {
        const temsys_real_t y_prev = dev->hist_y[i - 1u];
        const temsys_real_t y_curr = dev->hist_y[i];
        const bool crossed = positive_step
                                 ? (y_prev < target_y && y_curr >= target_y)
                                 : (y_prev > target_y && y_curr <= target_y);
        if (crossed) {
            const temsys_real_t dy = y_curr - y_prev;
            if (TEMSYS_FABS(dy) < (temsys_real_t)1e-12) {
                return dev->hist_t[i];
            }
            const temsys_real_t frac = (target_y - y_prev) / dy;
            return dev->hist_t[i - 1u] + (frac * (dev->hist_t[i] - dev->hist_t[i - 1u]));
        }
    }
    return dev->elapsed_s;
}

static void compute_relay_gains(struct ctrl_autotune_t *dev)
{
    const temsys_real_t count = (temsys_real_t)dev->min_cycles;
    const temsys_real_t avg_amp = dev->sum_amp / count;
    const temsys_real_t tu = dev->sum_period / count;
    const temsys_real_t relay_d = (temsys_real_t)0.5 * (dev->u_high - dev->u_low);

    if (avg_amp <= (temsys_real_t)1e-9 || tu <= (temsys_real_t)1e-9) {
        dev->state = CTRL_AUTOTUNE_STATE_ABORTED;
        dev->result.valid = false;
        return;
    }

    const temsys_real_t ku = ((temsys_real_t)4.0 * relay_d) / (TEMSYS_PI * avg_amp);
    temsys_real_t kp = (temsys_real_t)0.0;
    temsys_real_t ki = (temsys_real_t)0.0;
    temsys_real_t kd = (temsys_real_t)0.0;

    switch (dev->rule) {
        case CTRL_AUTOTUNE_RULE_IMC_LAMBDA:
            kp = ku / (temsys_real_t)3.2;
            ki = kp / ((temsys_real_t)2.2 * tu);
            kd = (temsys_real_t)0.0;
            break;
        case CTRL_AUTOTUNE_RULE_TYREUS_LUYBEN:
            kp = ku / (temsys_real_t)2.2;
            ki = kp / ((temsys_real_t)2.2 * tu);
            kd = kp * (tu / (temsys_real_t)6.3);
            break;
        case CTRL_AUTOTUNE_RULE_ZN_PI:
            kp = (temsys_real_t)0.45 * ku;
            ki = kp / (tu / (temsys_real_t)1.2);
            kd = (temsys_real_t)0.0;
            break;
        case CTRL_AUTOTUNE_RULE_ZN_PID:
            kp = (temsys_real_t)0.60 * ku;
            ki = kp / ((temsys_real_t)0.5 * tu);
            kd = kp * ((temsys_real_t)0.125 * tu);
            break;
    }

    dev->result.valid = true;
    dev->result.ultimate_gain_ku = ku;
    dev->result.ultimate_period_tu_s = tu;
    dev->result.asymmetry_ratio = (dev->sum_t_low > (temsys_real_t)1e-9)
                                      ? (dev->sum_t_high / dev->sum_t_low)
                                      : (temsys_real_t)1.0;
    dev->result.kp = kp;
    dev->result.ki = ki;
    dev->result.kd = kd;
    dev->result.control_time_constant_s = (dev->closed_loop_tau_s > (temsys_real_t)0.0)
                                              ? dev->closed_loop_tau_s
                                              : ((temsys_real_t)0.5 * tu);
    dev->state = CTRL_AUTOTUNE_STATE_DONE;
}

static void compute_step_fopdt_gains(struct ctrl_autotune_t *dev, temsys_real_t y_ss)
{
    const temsys_real_t dy = y_ss - dev->step_y0;
    if (TEMSYS_FABS(dy) < (temsys_real_t)1e-6 || TEMSYS_FABS(dev->step_du) < (temsys_real_t)1e-9) {
        dev->state = CTRL_AUTOTUNE_STATE_ABORTED;
        dev->result.valid = false;
        return;
    }

    const bool positive_step = (dy > (temsys_real_t)0.0);
    const temsys_real_t y_28 = dev->step_y0 + ((temsys_real_t)0.283 * dy);
    const temsys_real_t y_63 = dev->step_y0 + ((temsys_real_t)0.632 * dy);
    const temsys_real_t t_28 = interpolate_crossing_time(dev, y_28, positive_step);
    const temsys_real_t t_63 = interpolate_crossing_time(dev, y_63, positive_step);

    temsys_real_t tau = (temsys_real_t)1.5 * (t_63 - t_28);
    if (tau < dev->dt) {
        tau = dev->dt;
    }

    temsys_real_t theta = t_63 - tau - dev->filter_tau_s;
    if (theta < (temsys_real_t)0.0) {
        theta = (temsys_real_t)0.0;
    }

    const temsys_real_t kp_plant = dy / dev->step_du;
    temsys_real_t lambda = dev->closed_loop_tau_s;
    if (lambda <= (temsys_real_t)0.0) {
        const temsys_real_t theta_floor = (temsys_real_t)0.8 * theta;
        lambda = (tau > theta_floor) ? tau : theta_floor;
        if (lambda < dev->dt) {
            lambda = dev->dt;
        }
    }

    const temsys_real_t theta_eff = (theta > ((temsys_real_t)0.1 * tau))
                                        ? theta
                                        : ((temsys_real_t)0.1 * tau);
    temsys_real_t kp = (temsys_real_t)0.0;
    temsys_real_t ki = (temsys_real_t)0.0;
    temsys_real_t kd = (temsys_real_t)0.0;

    switch (dev->rule) {
        case CTRL_AUTOTUNE_RULE_IMC_LAMBDA: {
            const temsys_real_t ti_cap = (temsys_real_t)4.0 * (lambda + theta);
            const temsys_real_t ti = (tau < ti_cap) ? tau : ti_cap;
            kp = tau / (kp_plant * (lambda + theta));
            ki = kp / ti;
            kd = (temsys_real_t)0.0;
            break;
        }
        case CTRL_AUTOTUNE_RULE_TYREUS_LUYBEN: {
            const temsys_real_t ti = (tau > ((temsys_real_t)3.0 * theta_eff))
                                         ? tau
                                         : ((temsys_real_t)3.0 * theta_eff);
            kp = ((temsys_real_t)0.7 * tau) / (kp_plant * (theta_eff + ((temsys_real_t)0.5 * tau)));
            ki = kp / ti;
            kd = (temsys_real_t)0.0;
            break;
        }
        case CTRL_AUTOTUNE_RULE_ZN_PI:
            kp = ((temsys_real_t)0.9 * tau) / (kp_plant * theta_eff);
            ki = kp / ((temsys_real_t)3.33 * theta_eff);
            kd = (temsys_real_t)0.0;
            break;
        case CTRL_AUTOTUNE_RULE_ZN_PID:
            kp = ((temsys_real_t)1.2 * tau) / (kp_plant * theta_eff);
            ki = kp / ((temsys_real_t)2.0 * theta_eff);
            kd = kp * ((temsys_real_t)0.5 * theta_eff);
            break;
    }

    dev->result.valid = true;
    dev->result.plant_gain = kp_plant;
    dev->result.plant_time_constant_s = tau;
    dev->result.dead_time_s = theta;
    dev->result.delay_steps = (size_t)TEMSYS_ROUND(theta / dev->dt);
    dev->result.kp = kp;
    dev->result.ki = ki;
    dev->result.kd = kd;
    dev->result.control_time_constant_s = lambda;
    dev->state = CTRL_AUTOTUNE_STATE_DONE;
}

temsys_status_t ctrl_autotune_init(ctrl_autotune_storage_t *storage,
                                   const ctrl_autotune_config_t *config,
                                   ctrl_autotune_handle_t *ret_tuner)
{
    if (storage == NULL || config == NULL || ret_tuner == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    memset(storage, 0, sizeof(*storage));
    struct ctrl_autotune_t *dev = storage;
    dev->owns_struct = false;

    const temsys_status_t status = ctrl_autotune_setup(dev, config);
    if (status != TEMSYS_OK) {
        memset(storage, 0, sizeof(*storage));
        return status;
    }

    *ret_tuner = dev;
    return TEMSYS_OK;
}

temsys_status_t ctrl_autotune_deinit(ctrl_autotune_handle_t tuner)
{
    if (tuner == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!tuner->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    tuner->is_initialized = false;
    return TEMSYS_OK;
}

#if TEMSYS_ENABLE_DYNAMIC_ALLOC
temsys_status_t ctrl_autotune_create(const ctrl_autotune_config_t *config,
                                     ctrl_autotune_handle_t *ret_tuner)
{
    if (config == NULL || ret_tuner == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    struct ctrl_autotune_t *dev = (struct ctrl_autotune_t *)calloc(1u, sizeof(struct ctrl_autotune_t));
    if (dev == NULL) {
        return TEMSYS_ERR_NO_MEM;
    }

    dev->owns_struct = true;
    const temsys_status_t status = ctrl_autotune_setup(dev, config);
    if (status != TEMSYS_OK) {
        free(dev);
        return status;
    }

    *ret_tuner = dev;
    return TEMSYS_OK;
}

temsys_status_t ctrl_autotune_destroy(ctrl_autotune_handle_t tuner)
{
    if (tuner == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!tuner->owns_struct) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    tuner->is_initialized = false;
    free(tuner);
    return TEMSYS_OK;
}
#endif

temsys_status_t ctrl_autotune_reset(ctrl_autotune_handle_t tuner)
{
    if (tuner == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!tuner->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    ctrl_autotune_clear_runtime(tuner);
    return TEMSYS_OK;
}

temsys_status_t ctrl_autotune_start(ctrl_autotune_handle_t tuner)
{
    if (tuner == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!tuner->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    ctrl_autotune_clear_runtime(tuner);
    tuner->state = CTRL_AUTOTUNE_STATE_RUNNING;
    return TEMSYS_OK;
}

temsys_status_t ctrl_autotune_abort(ctrl_autotune_handle_t tuner)
{
    if (tuner == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!tuner->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    tuner->state = CTRL_AUTOTUNE_STATE_ABORTED;
    return TEMSYS_OK;
}

static temsys_status_t step_relay_mode(struct ctrl_autotune_t *tuner,
                                       temsys_real_t y,
                                       temsys_real_t *out_control_signal)
{
    if (!tuner->relay_started) {
        tuner->relay_started = true;
        tuner->relay_high = (y <= (tuner->setpoint + tuner->half_hyst));
        tuner->cycle_y_max = y;
        tuner->cycle_y_min = y;
        tuner->cycle_t_high = (temsys_real_t)0.0;
        tuner->cycle_t_low = (temsys_real_t)0.0;
    } else {
        if (y > tuner->cycle_y_max) {
            tuner->cycle_y_max = y;
        }
        if (y < tuner->cycle_y_min) {
            tuner->cycle_y_min = y;
        }

        if (tuner->relay_high) {
            tuner->cycle_t_high += tuner->dt;
            if (y >= (tuner->setpoint + tuner->half_hyst)) {
                tuner->relay_high = false;
            }
        } else {
            tuner->cycle_t_low += tuner->dt;
            if (y <= (tuner->setpoint - tuner->half_hyst)) {
                tuner->relay_high = true;
                if (tuner->cycles_seen > 0u) {
                    /* Discard cycle 0 as initial startup transient. */
                    const temsys_real_t amp = (temsys_real_t)0.5 * (tuner->cycle_y_max - tuner->cycle_y_min);
                    tuner->sum_amp += amp;
                    tuner->sum_period += (tuner->cycle_t_high + tuner->cycle_t_low);
                    tuner->sum_t_high += tuner->cycle_t_high;
                    tuner->sum_t_low += tuner->cycle_t_low;
                }
                tuner->cycles_seen++;
                tuner->cycle_y_max = y;
                tuner->cycle_y_min = y;
                tuner->cycle_t_high = (temsys_real_t)0.0;
                tuner->cycle_t_low = (temsys_real_t)0.0;

                if (tuner->cycles_seen > tuner->min_cycles) {
                    compute_relay_gains(tuner);
                    *out_control_signal = clamp_output(tuner, tuner->bias_output);
                    return (tuner->state == CTRL_AUTOTUNE_STATE_DONE)
                               ? TEMSYS_OK
                               : TEMSYS_ERR_FAULT_ACTIVE;
                }
            }
        }
    }

    tuner->elapsed_s += tuner->dt;
    *out_control_signal = tuner->relay_high ? tuner->u_high : tuner->u_low;
    return TEMSYS_OK;
}

static temsys_status_t step_fopdt_mode(struct ctrl_autotune_t *tuner,
                                       temsys_real_t y,
                                       temsys_real_t *out_control_signal)
{
    const temsys_real_t u_base = clamp_output(tuner, tuner->bias_output);
    const temsys_real_t u_step = tuner->u_high;

    if (!tuner->step_started) {
        tuner->step_started = true;
        tuner->step_y0 = y;
        tuner->step_du = u_step - u_base;
        tuner->step_ref_y = y;
        tuner->step_hold_s = (temsys_real_t)0.0;
        record_step_sample(tuner, (temsys_real_t)0.0, y);
        tuner->elapsed_s += tuner->dt;
        *out_control_signal = u_step;
        return TEMSYS_OK;
    }

    record_step_sample(tuner, tuner->elapsed_s, y);

    const temsys_real_t span = TEMSYS_FABS(y - tuner->step_y0);
    if (span > (temsys_real_t)1e-4) {
        const temsys_real_t band = (tuner->settle_band_ratio * span) + (temsys_real_t)1e-6;
        if (TEMSYS_FABS(y - tuner->step_ref_y) <= band) {
            tuner->step_hold_s += tuner->dt;
        } else {
            tuner->step_ref_y = y;
            tuner->step_hold_s = (temsys_real_t)0.0;
        }

        const temsys_real_t effective_hold_s = TEMSYS_FMAX(tuner->settle_hold_s,
                                                           (temsys_real_t)0.20 * tuner->elapsed_s);
        if (tuner->step_hold_s >= effective_hold_s) {
            compute_step_fopdt_gains(tuner, y);
            *out_control_signal = u_base;
            return (tuner->state == CTRL_AUTOTUNE_STATE_DONE)
                       ? TEMSYS_OK
                       : TEMSYS_ERR_FAULT_ACTIVE;
        }
    }

    tuner->elapsed_s += tuner->dt;
    *out_control_signal = u_step;
    return TEMSYS_OK;
}

temsys_status_t ctrl_autotune_step(ctrl_autotune_handle_t tuner,
                                   temsys_real_t measurement,
                                   temsys_real_t *out_control_signal,
                                   ctrl_autotune_state_t *out_state)
{
    if (tuner == NULL || out_control_signal == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!tuner->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    if (tuner->state == CTRL_AUTOTUNE_STATE_IDLE || tuner->state == CTRL_AUTOTUNE_STATE_DONE) {
        *out_control_signal = clamp_output(tuner, tuner->bias_output);
        if (out_state != NULL) {
            *out_state = tuner->state;
        }
        return TEMSYS_OK;
    }

    if (tuner->state == CTRL_AUTOTUNE_STATE_ABORTED || tuner->state == CTRL_AUTOTUNE_STATE_TIMEOUT) {
        *out_control_signal = clamp_output(tuner, tuner->safe_output);
        if (out_state != NULL) {
            *out_state = tuner->state;
        }
        return TEMSYS_ERR_FAULT_ACTIVE;
    }

#if TEMSYS_ENABLE_SAFETY_CHECKS
    if (!TEMSYS_ISFINITE(measurement)) {
        tuner->fault_flags |= TEMSYS_FAULT_NON_FINITE_INPUT;
        temsys_port_notify_fault("ctrl_autotune", TEMSYS_FAULT_NON_FINITE_INPUT);
        tuner->state = CTRL_AUTOTUNE_STATE_ABORTED;
        *out_control_signal = clamp_output(tuner, tuner->safe_output);
        if (out_state != NULL) {
            *out_state = tuner->state;
        }
        return TEMSYS_ERR_NON_FINITE;
    }

    if (tuner->meas_limits_enabled &&
        (measurement < tuner->meas_min || measurement > tuner->meas_max)) {
        tuner->fault_flags |= TEMSYS_FAULT_OUT_OF_RANGE;
        temsys_port_notify_fault("ctrl_autotune", TEMSYS_FAULT_OUT_OF_RANGE);
        tuner->state = CTRL_AUTOTUNE_STATE_ABORTED;
        *out_control_signal = clamp_output(tuner, tuner->safe_output);
        if (out_state != NULL) {
            *out_state = tuner->state;
        }
        return TEMSYS_ERR_FAULT_ACTIVE;
    }
#endif

    if (!tuner->has_filtered_y) {
        tuner->filtered_y = measurement;
        tuner->has_filtered_y = true;
    } else {
        tuner->filtered_y += tuner->filter_alpha * (measurement - tuner->filtered_y);
    }

    if (tuner->elapsed_s >= tuner->timeout_s) {
        tuner->fault_flags |= TEMSYS_FAULT_SAFE_STATE;
        temsys_port_notify_fault("ctrl_autotune", TEMSYS_FAULT_SAFE_STATE);
        tuner->state = CTRL_AUTOTUNE_STATE_TIMEOUT;
        *out_control_signal = clamp_output(tuner, tuner->safe_output);
        if (out_state != NULL) {
            *out_state = tuner->state;
        }
        return TEMSYS_ERR_FAULT_ACTIVE;
    }

    const temsys_status_t st = (tuner->method == CTRL_AUTOTUNE_METHOD_RELAY)
                                   ? step_relay_mode(tuner, tuner->filtered_y, out_control_signal)
                                   : step_fopdt_mode(tuner, tuner->filtered_y, out_control_signal);
    if (out_state != NULL) {
        *out_state = tuner->state;
    }
    return st;
}

temsys_status_t ctrl_autotune_get_state(ctrl_autotune_handle_t tuner,
                                        ctrl_autotune_state_t *out_state)
{
    if (tuner == NULL || out_state == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!tuner->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    *out_state = tuner->state;
    return TEMSYS_OK;
}

temsys_status_t ctrl_autotune_get_result(ctrl_autotune_handle_t tuner,
                                         ctrl_autotune_result_t *out_result)
{
    if (tuner == NULL || out_result == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!tuner->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    *out_result = tuner->result;
    return TEMSYS_OK;
}

temsys_status_t ctrl_autotune_get_fault_flags(ctrl_autotune_handle_t tuner,
                                              temsys_fault_flags_t *out_flags)
{
    if (tuner == NULL || out_flags == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!tuner->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    *out_flags = tuner->fault_flags;
    return TEMSYS_OK;
}

temsys_status_t ctrl_autotune_clear_fault_flags(ctrl_autotune_handle_t tuner)
{
    if (tuner == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!tuner->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    tuner->fault_flags = TEMSYS_FAULT_NONE;
    return TEMSYS_OK;
}
