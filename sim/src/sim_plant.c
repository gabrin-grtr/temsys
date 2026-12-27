/**
 * @file sim_plant.c
 * @brief Modular dynamic plant simulator implementation.
 */

#include "sim_plant.h"
#include <string.h>

struct sim_plant_t {
    sim_plant_type_t type;
    temsys_real_t dt;
    temsys_real_t gain;
    temsys_real_t zoh_a;
    temsys_real_t zoh_b;
    temsys_real_t wn;
    temsys_real_t zeta;

    const temsys_real_t *b_coeffs;
    size_t num_b;
    const temsys_real_t *a_coeffs;
    size_t num_a;
    temsys_real_t *iir_u_hist;
    temsys_real_t *iir_y_hist;

    temsys_real_t u_min;
    temsys_real_t u_max;
    bool has_limits;
    temsys_real_t deadzone;

    size_t delay_samples;
    temsys_real_t *delay_buffer;
    size_t delay_idx;

    temsys_real_t disturbance;
    sim_schedule_t disturbance_schedule;

    temsys_real_t state_y;
    temsys_real_t state_ydot;
    size_t step_count;
    bool is_initialized;
};

TEMSYS_STATIC_ASSERT(sizeof(((sim_plant_storage_t *)0)->bytes) >= sizeof(struct sim_plant_t), sim_plant_storage_size);

static temsys_real_t step_rk4_second_order(struct sim_plant_t *p, temsys_real_t u)
{
    const temsys_real_t dt = p->dt;
    const temsys_real_t wn2 = p->wn * p->wn;
    const temsys_real_t two_z_wn = (temsys_real_t)2.0 * p->zeta * p->wn;
    const temsys_real_t gain_u = p->gain * wn2 * u;

    const temsys_real_t y0 = p->state_y;
    const temsys_real_t v0 = p->state_ydot;

    const temsys_real_t k1_y = v0;
    const temsys_real_t k1_v = gain_u - (two_z_wn * v0) - (wn2 * y0);

    const temsys_real_t y1 = y0 + ((temsys_real_t)0.5 * dt * k1_y);
    const temsys_real_t v1 = v0 + ((temsys_real_t)0.5 * dt * k1_v);
    const temsys_real_t k2_y = v1;
    const temsys_real_t k2_v = gain_u - (two_z_wn * v1) - (wn2 * y1);

    const temsys_real_t y2 = y0 + ((temsys_real_t)0.5 * dt * k2_y);
    const temsys_real_t v2 = v0 + ((temsys_real_t)0.5 * dt * k2_v);
    const temsys_real_t k3_y = v2;
    const temsys_real_t k3_v = gain_u - (two_z_wn * v2) - (wn2 * y2);

    const temsys_real_t y3 = y0 + (dt * k3_y);
    const temsys_real_t v3 = v0 + (dt * k3_v);
    const temsys_real_t k4_y = v3;
    const temsys_real_t k4_v = gain_u - (two_z_wn * v3) - (wn2 * y3);

    p->state_y = y0 + ((dt / (temsys_real_t)6.0) * (k1_y + ((temsys_real_t)2.0 * k2_y) + ((temsys_real_t)2.0 * k3_y) + k4_y));
    p->state_ydot = v0 + ((dt / (temsys_real_t)6.0) * (k1_v + ((temsys_real_t)2.0 * k2_v) + ((temsys_real_t)2.0 * k3_v) + k4_v));

    return p->state_y;
}

temsys_status_t sim_plant_init(sim_plant_storage_t *storage,
                            const sim_plant_config_t *config,
                            sim_plant_handle_t *ret_plant)
{
    if (storage == NULL || config == NULL || ret_plant == NULL ||
        !TEMSYS_ISFINITE(config->sample_period_s) || config->sample_period_s <= (temsys_real_t)0.0) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    if (!TEMSYS_ISFINITE(config->u_min) || !TEMSYS_ISFINITE(config->u_max) ||
        !TEMSYS_ISFINITE(config->deadzone) || config->deadzone < (temsys_real_t)0.0 ||
        !TEMSYS_ISFINITE(config->disturbance)) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    const bool unbounded = (config->u_min == (temsys_real_t)0.0 && config->u_max == (temsys_real_t)0.0);
    if (!unbounded && config->u_max <= config->u_min) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    if (config->delay_samples > 0u && config->delay_buffer == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    memset(storage, 0, sizeof(*storage));
    struct sim_plant_t *p = (struct sim_plant_t *)(void *)storage->bytes;
    p->type = config->type;
    p->dt = config->sample_period_s;

    switch (config->type) {
    case SIM_PLANT_FIRST_ORDER:
        if (!TEMSYS_ISFINITE(config->gain) || !TEMSYS_ISFINITE(config->tau_s) || config->tau_s <= (temsys_real_t)0.0) {
            return TEMSYS_ERR_INVALID_ARG;
        }
        p->gain = config->gain;
        p->zoh_a = TEMSYS_EXP(-config->sample_period_s / config->tau_s);
        p->zoh_b = config->gain * ((temsys_real_t)1.0 - p->zoh_a);
        break;

    case SIM_PLANT_SECOND_ORDER:
        if (!TEMSYS_ISFINITE(config->gain) || !TEMSYS_ISFINITE(config->natural_freq_rad_s) ||
            config->natural_freq_rad_s <= (temsys_real_t)0.0 ||
            !TEMSYS_ISFINITE(config->damping_ratio) || config->damping_ratio < (temsys_real_t)0.0) {
            return TEMSYS_ERR_INVALID_ARG;
        }
        p->gain = config->gain;
        p->wn = config->natural_freq_rad_s;
        p->zeta = config->damping_ratio;
        break;

    case SIM_PLANT_INTEGRATOR:
        if (!TEMSYS_ISFINITE(config->gain)) {
            return TEMSYS_ERR_INVALID_ARG;
        }
        p->gain = config->gain;
        break;

    case SIM_PLANT_DISCRETE_IIR:
        if (config->b_coeffs == NULL || config->num_b == 0u || config->iir_state_buf == NULL ||
            (config->num_a > 0u && config->a_coeffs == NULL)) {
            return TEMSYS_ERR_INVALID_ARG;
        }
        p->b_coeffs = config->b_coeffs;
        p->num_b = config->num_b;
        p->a_coeffs = config->a_coeffs;
        p->num_a = config->num_a;
        p->iir_u_hist = &config->iir_state_buf[0];
        p->iir_y_hist = &config->iir_state_buf[config->num_b];
        memset(config->iir_state_buf, 0, sizeof(temsys_real_t) * (config->num_b + config->num_a));
        break;

    default:
        return TEMSYS_ERR_INVALID_ARG;
    }

    p->u_min = config->u_min;
    p->u_max = config->u_max;
    p->has_limits = !unbounded;
    p->deadzone = config->deadzone;

    p->delay_samples = config->delay_samples;
    p->delay_buffer = config->delay_buffer;
    if (p->delay_samples > 0u) {
        memset(p->delay_buffer, 0, sizeof(temsys_real_t) * p->delay_samples);
    }

    p->disturbance = config->disturbance;
    p->disturbance_schedule = config->disturbance_schedule;
    p->is_initialized = true;

    *ret_plant = p;
    return TEMSYS_OK;
}

temsys_status_t sim_plant_reset(sim_plant_handle_t plant)
{
    if (plant == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!plant->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    plant->state_y = (temsys_real_t)0.0;
    plant->state_ydot = (temsys_real_t)0.0;
    plant->delay_idx = 0u;
    plant->step_count = 0u;

    if (plant->delay_samples > 0u && plant->delay_buffer != NULL) {
        memset(plant->delay_buffer, 0, sizeof(temsys_real_t) * plant->delay_samples);
    }
    if (plant->type == SIM_PLANT_DISCRETE_IIR && plant->iir_u_hist != NULL) {
        memset(plant->iir_u_hist, 0, sizeof(temsys_real_t) * (plant->num_b + plant->num_a));
    }

    return TEMSYS_OK;
}

temsys_status_t sim_plant_set_disturbance(sim_plant_handle_t plant,
                                       temsys_real_t disturbance,
                                       sim_schedule_t schedule)
{
    if (plant == NULL || !TEMSYS_ISFINITE(disturbance)) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!plant->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    plant->disturbance = disturbance;
    plant->disturbance_schedule = schedule;
    return TEMSYS_OK;
}

temsys_status_t sim_plant_step(sim_plant_handle_t plant,
                            temsys_real_t control_input,
                            temsys_real_t *out_y_clean)
{
    if (plant == NULL || out_y_clean == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!plant->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    if (!TEMSYS_ISFINITE(control_input)) {
        return TEMSYS_ERR_NON_FINITE;
    }

    temsys_real_t u = control_input;
    if (plant->has_limits) {
        u = TEMSYS_CLAMP(u, plant->u_min, plant->u_max);
    }

    if (plant->deadzone > (temsys_real_t)0.0) {
        if (TEMSYS_FABS(u) <= plant->deadzone) {
            u = (temsys_real_t)0.0;
        } else if (u > (temsys_real_t)0.0) {
            u -= plant->deadzone;
        } else {
            u += plant->deadzone;
        }
    }

    const temsys_real_t t_s = (temsys_real_t)plant->step_count * plant->dt;
    if (plant->disturbance != (temsys_real_t)0.0 && sim_schedule_active(&plant->disturbance_schedule, t_s)) {
        u += plant->disturbance;
    }

    if (plant->delay_samples > 0u) {
        const temsys_real_t delayed = plant->delay_buffer[plant->delay_idx];
        plant->delay_buffer[plant->delay_idx] = u;
        plant->delay_idx = (plant->delay_idx + 1u) % plant->delay_samples;
        u = delayed;
    }

    temsys_real_t y = (temsys_real_t)0.0;
    switch (plant->type) {
    case SIM_PLANT_FIRST_ORDER:
        plant->state_y = (plant->zoh_a * plant->state_y) + (plant->zoh_b * u);
        y = plant->state_y;
        break;

    case SIM_PLANT_SECOND_ORDER:
        y = step_rk4_second_order(plant, u);
        break;

    case SIM_PLANT_INTEGRATOR:
        plant->state_y += plant->gain * plant->dt * u;
        y = plant->state_y;
        break;

    case SIM_PLANT_DISCRETE_IIR: {
        for (size_t i = plant->num_b - 1u; i > 0u; --i) {
            plant->iir_u_hist[i] = plant->iir_u_hist[i - 1u];
        }
        plant->iir_u_hist[0] = u;

        temsys_real_t acc = (temsys_real_t)0.0;
        for (size_t i = 0u; i < plant->num_b; ++i) {
            acc += plant->b_coeffs[i] * plant->iir_u_hist[i];
        }
        for (size_t j = 0u; j < plant->num_a; ++j) {
            acc -= plant->a_coeffs[j] * plant->iir_y_hist[j];
        }

        if (plant->num_a > 0u) {
            for (size_t j = plant->num_a - 1u; j > 0u; --j) {
                plant->iir_y_hist[j] = plant->iir_y_hist[j - 1u];
            }
            plant->iir_y_hist[0] = acc;
        }
        plant->state_y = acc;
        y = acc;
        break;
    }

    default:
        return TEMSYS_ERR_INVALID_STATE;
    }

    plant->step_count++;
    *out_y_clean = y;
    return TEMSYS_OK;
}

temsys_status_t sim_plant_get_output(sim_plant_handle_t plant, temsys_real_t *out_y_clean)
{
    if (plant == NULL || out_y_clean == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!plant->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    *out_y_clean = plant->state_y;
    return TEMSYS_OK;
}
