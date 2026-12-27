/**
 * @file sim_sensor.c
 * @brief Deterministic sensor channel simulator implementation.
 */

#include "sim_sensor.h"
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

struct sim_sensor_t {
    csc_real_t dt;
    uint32_t initial_seed;
    uint32_t rng_state;

    csc_real_t bias;
    csc_real_t drift_per_s;
    csc_real_t drift_accum;

    csc_real_t noise_std;
    sim_schedule_t noise_schedule;
    csc_real_t quantization_step;

    csc_real_t outlier_magnitude;
    csc_real_t outlier_prob;
    bool enable_scheduled_outlier;
    sim_schedule_t outlier_schedule;

    csc_real_t dropout_prob;
    bool enable_scheduled_dropout;
    sim_schedule_t dropout_schedule;

    bool enable_non_finite;
    sim_schedule_t non_finite_schedule;

    csc_real_t last_output;
    bool has_last_output;
    size_t step_count;
    bool is_initialized;
};

CSC_STATIC_ASSERT(sizeof(((sim_sensor_storage_t *)0)->bytes) >= sizeof(struct sim_sensor_t), sim_sensor_storage_size);

static uint32_t xorshift32(uint32_t *state)
{
    uint32_t x = *state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *state = x;
    return x;
}

static csc_real_t rand_uniform01(uint32_t *state)
{
    const uint32_t r = xorshift32(state);
    /* Map to (0, 1] so log() in Box-Muller never receives 0. */
    return ((csc_real_t)(r >> 8) + (csc_real_t)1.0) / (csc_real_t)16777216.0;
}

static csc_real_t rand_normal(uint32_t *state)
{
    const csc_real_t u1 = rand_uniform01(state);
    const csc_real_t u2 = rand_uniform01(state);
    const csc_real_t mag = CSC_SQRT((csc_real_t)-2.0 * CSC_LOG(u1));
    return mag * CSC_COS((csc_real_t)2.0 * (csc_real_t)M_PI * u2);
}

csc_status_t sim_sensor_init(sim_sensor_storage_t *storage,
                             const sim_sensor_config_t *config,
                             sim_sensor_handle_t *ret_sensor)
{
    if (storage == NULL || config == NULL || ret_sensor == NULL ||
        !CSC_ISFINITE(config->sample_period_s) || config->sample_period_s <= (csc_real_t)0.0) {
        return CSC_ERR_INVALID_ARG;
    }

    if (!CSC_ISFINITE(config->bias) || !CSC_ISFINITE(config->drift_per_s) ||
        !CSC_ISFINITE(config->noise_std) || config->noise_std < (csc_real_t)0.0 ||
        !CSC_ISFINITE(config->quantization_step) || config->quantization_step < (csc_real_t)0.0 ||
        !CSC_ISFINITE(config->outlier_magnitude) ||
        !CSC_ISFINITE(config->outlier_prob) || config->outlier_prob < (csc_real_t)0.0 || config->outlier_prob > (csc_real_t)1.0 ||
        !CSC_ISFINITE(config->dropout_prob) || config->dropout_prob < (csc_real_t)0.0 || config->dropout_prob > (csc_real_t)1.0) {
        return CSC_ERR_INVALID_ARG;
    }

    memset(storage, 0, sizeof(*storage));
    struct sim_sensor_t *s = (struct sim_sensor_t *)(void *)storage->bytes;

    s->dt = config->sample_period_s;
    s->initial_seed = (config->seed == 0u) ? 0x9E3779B9u : config->seed;
    s->rng_state = s->initial_seed;

    s->bias = config->bias;
    s->drift_per_s = config->drift_per_s;
    s->noise_std = config->noise_std;
    s->noise_schedule = config->noise_schedule;
    s->quantization_step = config->quantization_step;

    s->outlier_magnitude = config->outlier_magnitude;
    s->outlier_prob = config->outlier_prob;
    s->enable_scheduled_outlier = config->enable_scheduled_outlier;
    s->outlier_schedule = config->outlier_schedule;

    s->dropout_prob = config->dropout_prob;
    s->enable_scheduled_dropout = config->enable_scheduled_dropout;
    s->dropout_schedule = config->dropout_schedule;

    s->enable_non_finite = config->enable_non_finite;
    s->non_finite_schedule = config->non_finite_schedule;

    s->is_initialized = true;
    *ret_sensor = s;
    return CSC_OK;
}

csc_status_t sim_sensor_reset(sim_sensor_handle_t sensor)
{
    if (sensor == NULL) {
        return CSC_ERR_INVALID_ARG;
    }
    if (!sensor->is_initialized) {
        return CSC_ERR_INVALID_STATE;
    }

    sensor->rng_state = sensor->initial_seed;
    sensor->drift_accum = (csc_real_t)0.0;
    sensor->last_output = (csc_real_t)0.0;
    sensor->has_last_output = false;
    sensor->step_count = 0u;

    return CSC_OK;
}

csc_status_t sim_sensor_apply(sim_sensor_handle_t sensor,
                              csc_real_t y_clean,
                              csc_real_t *out_y_meas)
{
    if (sensor == NULL || out_y_meas == NULL) {
        return CSC_ERR_INVALID_ARG;
    }
    if (!sensor->is_initialized) {
        return CSC_ERR_INVALID_STATE;
    }
    if (!CSC_ISFINITE(y_clean)) {
        return CSC_ERR_NON_FINITE;
    }

    const csc_real_t t_s = (csc_real_t)sensor->step_count * sensor->dt;

    if (sensor->enable_non_finite && sim_schedule_active(&sensor->non_finite_schedule, t_s)) {
        sensor->step_count++;
        *out_y_meas = (csc_real_t)NAN;
        return CSC_OK;
    }

    const bool scheduled_dropout = sensor->enable_scheduled_dropout &&
                                   sim_schedule_active(&sensor->dropout_schedule, t_s);
    const bool random_dropout = (sensor->dropout_prob > (csc_real_t)0.0) &&
                                (rand_uniform01(&sensor->rng_state) < sensor->dropout_prob);

    if ((scheduled_dropout || random_dropout) && sensor->has_last_output) {
        sensor->drift_accum += sensor->drift_per_s * sensor->dt;
        sensor->step_count++;
        *out_y_meas = sensor->last_output;
        return CSC_OK;
    }

    csc_real_t y = y_clean + sensor->bias + sensor->drift_accum;
    sensor->drift_accum += sensor->drift_per_s * sensor->dt;

    if (sensor->noise_std > (csc_real_t)0.0 && sim_schedule_active(&sensor->noise_schedule, t_s)) {
        y += sensor->noise_std * rand_normal(&sensor->rng_state);
    }

    if (sensor->outlier_magnitude != (csc_real_t)0.0) {
        const bool scheduled_outlier = sensor->enable_scheduled_outlier &&
                                       sim_schedule_active(&sensor->outlier_schedule, t_s);
        const bool random_outlier = (sensor->outlier_prob > (csc_real_t)0.0) &&
                                    (rand_uniform01(&sensor->rng_state) < sensor->outlier_prob);
        if (scheduled_outlier || random_outlier) {
            y += sensor->outlier_magnitude;
        }
    }

    if (sensor->quantization_step > (csc_real_t)0.0) {
        y = CSC_ROUND(y / sensor->quantization_step) * sensor->quantization_step;
    }

    sensor->last_output = y;
    sensor->has_last_output = true;
    sensor->step_count++;
    *out_y_meas = y;
    return CSC_OK;
}
