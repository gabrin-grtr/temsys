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
    temsys_real_t dt;
    uint32_t initial_seed;
    uint32_t rng_state;

    temsys_real_t bias;
    temsys_real_t drift_per_s;
    temsys_real_t drift_accum;

    temsys_real_t noise_std;
    sim_schedule_t noise_schedule;
    temsys_real_t quantization_step;

    temsys_real_t outlier_magnitude;
    temsys_real_t outlier_prob;
    bool enable_scheduled_outlier;
    sim_schedule_t outlier_schedule;

    temsys_real_t dropout_prob;
    size_t dropout_burst_min;
    size_t dropout_burst_max;
    size_t dropout_burst_rem;
    bool enable_scheduled_dropout;
    sim_schedule_t dropout_schedule;

    size_t latency_samples;
    size_t latency_len;
    size_t latency_head;
    size_t latency_filled;
    temsys_real_t *latency_buf;

    bool enable_non_finite;
    sim_schedule_t non_finite_schedule;

    temsys_real_t last_output;
    bool has_last_output;
    size_t step_count;
    bool is_initialized;
};

TEMSYS_STATIC_ASSERT(sizeof(((sim_sensor_storage_t *)0)->bytes) >= sizeof(struct sim_sensor_t), sim_sensor_storage_size);

static uint32_t xorshift32(uint32_t *state)
{
    uint32_t x = *state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *state = x;
    return x;
}

static temsys_real_t rand_uniform01(uint32_t *state)
{
    const uint32_t r = xorshift32(state);
    /* Map to (0, 1] so log() in Box-Muller never receives 0. */
    return ((temsys_real_t)(r >> 8) + (temsys_real_t)1.0) / (temsys_real_t)16777216.0;
}

static temsys_real_t rand_normal(uint32_t *state)
{
    const temsys_real_t u1 = rand_uniform01(state);
    const temsys_real_t u2 = rand_uniform01(state);
    const temsys_real_t mag = TEMSYS_SQRT((temsys_real_t)-2.0 * TEMSYS_LOG(u1));
    return mag * TEMSYS_COS((temsys_real_t)2.0 * (temsys_real_t)M_PI * u2);
}

temsys_status_t sim_sensor_init(sim_sensor_storage_t *storage,
                             const sim_sensor_config_t *config,
                             sim_sensor_handle_t *ret_sensor)
{
    if (storage == NULL || config == NULL || ret_sensor == NULL ||
        !TEMSYS_ISFINITE(config->sample_period_s) || config->sample_period_s <= (temsys_real_t)0.0) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    if (!TEMSYS_ISFINITE(config->bias) || !TEMSYS_ISFINITE(config->drift_per_s) ||
        !TEMSYS_ISFINITE(config->noise_std) || config->noise_std < (temsys_real_t)0.0 ||
        !TEMSYS_ISFINITE(config->quantization_step) || config->quantization_step < (temsys_real_t)0.0 ||
        !TEMSYS_ISFINITE(config->outlier_magnitude) ||
        !TEMSYS_ISFINITE(config->outlier_prob) || config->outlier_prob < (temsys_real_t)0.0 || config->outlier_prob > (temsys_real_t)1.0 ||
        !TEMSYS_ISFINITE(config->dropout_prob) || config->dropout_prob < (temsys_real_t)0.0 || config->dropout_prob > (temsys_real_t)1.0 ||
        (config->dropout_burst_max > 0u && config->dropout_burst_min > config->dropout_burst_max) ||
        (config->latency_samples > 0u && config->latency_buffer == NULL)) {
        return TEMSYS_ERR_INVALID_ARG;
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
    s->dropout_burst_min = (config->dropout_burst_min > 0u) ? config->dropout_burst_min : 1u;
    s->dropout_burst_max = config->dropout_burst_max;
    s->dropout_burst_rem = 0u;
    s->enable_scheduled_dropout = config->enable_scheduled_dropout;
    s->dropout_schedule = config->dropout_schedule;

    s->latency_samples = config->latency_samples;
    s->latency_len = config->latency_samples + 1u;
    s->latency_head = 0u;
    s->latency_filled = 0u;
    s->latency_buf = config->latency_buffer;
    if (s->latency_samples > 0u) {
        memset(s->latency_buf, 0, sizeof(temsys_real_t) * s->latency_len);
    }

    s->enable_non_finite = config->enable_non_finite;
    s->non_finite_schedule = config->non_finite_schedule;

    s->is_initialized = true;
    *ret_sensor = s;
    return TEMSYS_OK;
}

temsys_status_t sim_sensor_reset(sim_sensor_handle_t sensor)
{
    if (sensor == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!sensor->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    sensor->rng_state = sensor->initial_seed;
    sensor->drift_accum = (temsys_real_t)0.0;
    sensor->dropout_burst_rem = 0u;
    sensor->latency_head = 0u;
    sensor->latency_filled = 0u;
    if (sensor->latency_samples > 0u && sensor->latency_buf != NULL) {
        memset(sensor->latency_buf, 0, sizeof(temsys_real_t) * sensor->latency_len);
    }
    sensor->last_output = (temsys_real_t)0.0;
    sensor->has_last_output = false;
    sensor->step_count = 0u;

    return TEMSYS_OK;
}

temsys_status_t sim_sensor_apply(sim_sensor_handle_t sensor,
                              temsys_real_t y_clean,
                              temsys_real_t *out_y_meas)
{
    if (sensor == NULL || out_y_meas == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!sensor->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    if (!TEMSYS_ISFINITE(y_clean)) {
        return TEMSYS_ERR_NON_FINITE;
    }

    const temsys_real_t t_s = (temsys_real_t)sensor->step_count * sensor->dt;

    if (sensor->enable_non_finite && sim_schedule_active(&sensor->non_finite_schedule, t_s)) {
        sensor->step_count++;
        *out_y_meas = (temsys_real_t)NAN;
        return TEMSYS_OK;
    }

    const bool scheduled_dropout = sensor->enable_scheduled_dropout &&
                                   sim_schedule_active(&sensor->dropout_schedule, t_s);
    bool burst_dropout = false;
    if (sensor->dropout_burst_rem > 0u) {
        sensor->dropout_burst_rem--;
        burst_dropout = true;
    } else if ((sensor->dropout_prob > (temsys_real_t)0.0) &&
               (rand_uniform01(&sensor->rng_state) < sensor->dropout_prob)) {
        burst_dropout = true;
        if (sensor->dropout_burst_max > 1u) {
            const size_t min_len = (sensor->dropout_burst_min <= sensor->dropout_burst_max)
                                       ? sensor->dropout_burst_min
                                       : sensor->dropout_burst_max;
            const size_t span = (sensor->dropout_burst_max - min_len) + 1u;
            const size_t chosen = min_len + ((size_t)xorshift32(&sensor->rng_state) % span);
            sensor->dropout_burst_rem = (chosen > 1u) ? (chosen - 1u) : 0u;
        }
    }

    if ((scheduled_dropout || burst_dropout) && sensor->has_last_output) {
        sensor->drift_accum += sensor->drift_per_s * sensor->dt;
        sensor->step_count++;
        *out_y_meas = sensor->last_output;
        return TEMSYS_OK;
    }

    temsys_real_t y = y_clean + sensor->bias + sensor->drift_accum;
    sensor->drift_accum += sensor->drift_per_s * sensor->dt;

    if (sensor->noise_std > (temsys_real_t)0.0 && sim_schedule_active(&sensor->noise_schedule, t_s)) {
        y += sensor->noise_std * rand_normal(&sensor->rng_state);
    }

    if (sensor->outlier_magnitude != (temsys_real_t)0.0) {
        const bool scheduled_outlier = sensor->enable_scheduled_outlier &&
                                       sim_schedule_active(&sensor->outlier_schedule, t_s);
        const bool random_outlier = (sensor->outlier_prob > (temsys_real_t)0.0) &&
                                    (rand_uniform01(&sensor->rng_state) < sensor->outlier_prob);
        if (scheduled_outlier || random_outlier) {
            y += sensor->outlier_magnitude;
        }
    }

    if (sensor->quantization_step > (temsys_real_t)0.0) {
        y = TEMSYS_ROUND(y / sensor->quantization_step) * sensor->quantization_step;
    }

    if (sensor->latency_samples > 0u) {
        sensor->latency_buf[sensor->latency_head] = y;
        const size_t read_idx = (sensor->latency_filled < sensor->latency_samples)
                                    ? 0u
                                    : ((sensor->latency_head + 1u) % sensor->latency_len);
        const temsys_real_t delayed = sensor->latency_buf[read_idx];
        sensor->latency_head = (sensor->latency_head + 1u) % sensor->latency_len;
        if (sensor->latency_filled < sensor->latency_samples) {
            sensor->latency_filled++;
        }
        y = delayed;
    }

    sensor->last_output = y;
    sensor->has_last_output = true;
    sensor->step_count++;
    *out_y_meas = y;
    return TEMSYS_OK;
}
