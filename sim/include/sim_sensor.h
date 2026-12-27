/**
 * @file sim_sensor.h
 * @brief Deterministic sensor channel simulator (noise, drift, quantization, and faults).
 *
 * Processing pipeline per sample:
 *   y_clean -> +bias + drift -> +gaussian_noise -> +outliers -> quantize -> dropout/non_finite -> y_meas
 */

#pragma once

#include "sim_schedule.h"

#ifdef __cplusplus
extern "C" {
#endif

#define SIM_SENSOR_STORAGE_BYTES 320u

typedef struct {
    union {
        void *align_ptr;
        temsys_real_t align_real;
        uint64_t align_u64;
    } _align;
    uint8_t bytes[SIM_SENSOR_STORAGE_BYTES];
} sim_sensor_storage_t;

typedef struct {
    temsys_real_t sample_period_s; /**< Sampling period [s] (> 0) */
    uint32_t seed;              /**< PRNG seed (0 uses a fixed non-zero default seed) */

    /* Additive bias and linear thermal drift */
    temsys_real_t bias;
    temsys_real_t drift_per_s;     /**< Drift rate [units/s] */

    /* Gaussian white noise */
    temsys_real_t noise_std;       /**< Standard deviation (>= 0; 0 disables) */
    sim_schedule_t noise_schedule;

    /* Uniform quantization step (0 disables; e.g. 3.3f / 4096.0f for 12-bit ADC) */
    temsys_real_t quantization_step;

    /* Impulsive outliers (random via outlier_prob or deterministic via outlier_schedule) */
    temsys_real_t outlier_magnitude;
    temsys_real_t outlier_prob;    /**< Per-sample probability in [0, 1] */
    bool enable_scheduled_outlier;
    sim_schedule_t outlier_schedule;

    /* Sample freeze / packet dropout (holds last valid output) */
    temsys_real_t dropout_prob;    /**< Per-sample probability in [0, 1] */
    bool enable_scheduled_dropout;
    sim_schedule_t dropout_schedule;

    /* Deterministic NaN injection for safety testing */
    bool enable_non_finite;
    sim_schedule_t non_finite_schedule;
} sim_sensor_config_t;

#define SIM_SENSOR_DEFAULT(dt_s, seed_val) \
    {                                      \
        .sample_period_s = (dt_s),         \
        .seed = (seed_val)                 \
    }

typedef struct sim_sensor_t *sim_sensor_handle_t;

temsys_status_t sim_sensor_init(sim_sensor_storage_t *storage,
                             const sim_sensor_config_t *config,
                             sim_sensor_handle_t *ret_sensor);

temsys_status_t sim_sensor_reset(sim_sensor_handle_t sensor);

temsys_status_t sim_sensor_apply(sim_sensor_handle_t sensor,
                              temsys_real_t y_clean,
                              temsys_real_t *out_y_meas);

#ifdef __cplusplus
}
#endif
