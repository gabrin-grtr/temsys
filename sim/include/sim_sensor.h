/**
 * @file sim_sensor.h
 * @brief Sensor channel model with noise, drift, quantization, and faults.
 *
 * Processing pipeline per sample:
 *   y_clean -> bias + drift -> Gaussian noise -> outliers -> quantize -> bus latency -> y_meas
 *   (overridden by dropout freeze or scheduled non-finite injection)
 */

#pragma once

#include "sim_schedule.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Number of temsys_real_t elements required in config->latency_buffer. */
#define SIM_SENSOR_LATENCY_BUFFER_SIZE(latency_samples) ((latency_samples) + 1u)
typedef struct {
    temsys_real_t sample_period_s; /**< Sampling period [s], greater than 0 */
    uint32_t seed;                 /**< PRNG seed. Zero selects a fixed non-zero default */

    /* Additive bias and linear thermal drift. */
    temsys_real_t bias;            /**< Constant offset [meas] */
    temsys_real_t drift_per_s;     /**< Drift rate [meas/s] */

    /* Gaussian white noise. */
    temsys_real_t noise_std;       /**< Standard deviation [meas], non-negative. Zero disables */
    sim_schedule_t noise_schedule;

    /* Uniform quantization step. Zero disables. */
    temsys_real_t quantization_step; /**< Quantization step [meas], non-negative */

    /* Impulsive outliers triggered by probability or schedule. */
    temsys_real_t outlier_magnitude; /**< Additive spike magnitude [meas] */
    temsys_real_t outlier_prob;    /**< Per-sample probability in [0, 1] */
    bool enable_scheduled_outlier;
    sim_schedule_t outlier_schedule;

    /* Sample freeze holding the last valid output. */
    temsys_real_t dropout_prob;    /**< Per-sample probability in [0, 1] */
    size_t dropout_burst_min;      /**< Minimum burst length [samples] when a random dropout triggers */
    size_t dropout_burst_max;      /**< Maximum burst length [samples]. Zero selects single-sample dropout */
    bool enable_scheduled_dropout;
    sim_schedule_t dropout_schedule;

    /* Measurement bus latency independent of plant transport delay. Zero disables. */
    size_t latency_samples;        /**< Measurement delay [samples] */
    temsys_real_t *latency_buffer; /**< Caller buffer of SIM_SENSOR_LATENCY_BUFFER_SIZE(latency_samples) elements */

    /* Scheduled NaN injection for safety testing. */
    bool enable_non_finite;
    sim_schedule_t non_finite_schedule;
} sim_sensor_config_t;

#define SIM_SENSOR_DEFAULT(dt_s, seed_val) \
    {                                      \
        .sample_period_s = (dt_s),         \
        .seed = (seed_val)                 \
    }

/** @cond INTERNAL */
struct sim_sensor_t {
    size_t dropout_burst_min;
    size_t dropout_burst_max;
    size_t dropout_burst_rem;
    size_t latency_samples;
    size_t latency_len;
    size_t latency_head;
    size_t latency_filled;
    temsys_real_t *latency_buf;
    size_t step_count;
    sim_schedule_t noise_schedule;
    sim_schedule_t outlier_schedule;
    sim_schedule_t dropout_schedule;
    sim_schedule_t non_finite_schedule;
    temsys_real_t dt;
    temsys_real_t bias;
    temsys_real_t drift_per_s;
    temsys_real_t drift_accum;
    temsys_real_t noise_std;
    temsys_real_t quantization_step;
    temsys_real_t outlier_magnitude;
    temsys_real_t outlier_prob;
    temsys_real_t dropout_prob;
    temsys_real_t last_output;
    uint32_t initial_seed;
    uint32_t rng_state;
    bool enable_scheduled_outlier;
    bool enable_scheduled_dropout;
    bool enable_non_finite;
    bool has_last_output;
    bool is_initialized;
};
/** @endcond */

typedef struct sim_sensor_t sim_sensor_storage_t;
typedef struct sim_sensor_t *sim_sensor_handle_t;
#define SIM_SENSOR_STORAGE_BYTES sizeof(sim_sensor_storage_t)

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
