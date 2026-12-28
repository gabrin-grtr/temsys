/**
 * @file sim_interface.h
 * @brief Interchangeable controller and estimator contracts for host SIL loops.
 *
 * Allows Temsys modules and external C blocks to be evaluated under identical
 * plant dynamics, sensor faults, timing jitter, and performance metrics.
 */

#pragma once

#include "sim_metrics.h"
#include "sim_plant.h"
#include "sim_sensor.h"
#include "sim_signal.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    void *ctx;
    temsys_status_t (*reset)(void *ctx); /**< Optional reset hook; may be NULL */
    temsys_status_t (*step)(void *ctx,
                            temsys_real_t setpoint,
                            temsys_real_t measurement,
                            temsys_real_t dt_s,
                            temsys_real_t *out_u);
} sim_controller_if_t;

typedef struct {
    void *ctx;
    temsys_status_t (*reset)(void *ctx); /**< Optional reset hook; may be NULL */
    temsys_status_t (*predict)(void *ctx, temsys_real_t dt_s);
    temsys_status_t (*update)(void *ctx, temsys_real_t measurement, temsys_real_t meas_var);
    temsys_status_t (*get_state)(void *ctx, temsys_real_t *out_state, size_t max_dim);
} sim_estimator_if_t;

typedef struct {
    temsys_real_t sample_period_s; /**< Nominal sampling period [s], greater than 0 */
    size_t num_steps;              /**< Simulation step count [samples], greater than 0 */
    temsys_real_t dt_jitter_ratio; /**< Optional uniform dt jitter bound in [0, 0.5). Zero disables */
    uint32_t jitter_seed;          /**< PRNG seed for timing jitter. Zero selects a fixed default */
    temsys_real_t meas_var;        /**< Measurement variance [meas²] passed to estimator when present */
    FILE *csv_out;                 /**< Optional FILE stream for CSV trace output; may be NULL */
} sim_loop_config_t;

/**
 * @brief Run a closed-loop SIL simulation using generic controller and optional estimator contracts.
 *
 * Resets plant, sensor, metrics, and provided hooks before stepping num_steps
 * samples. When estimator is non-NULL, its first state entry feeds both the
 * controller and metrics y_eval.
 */
temsys_status_t sim_run_closed_loop(sim_plant_handle_t plant,
                                    sim_sensor_handle_t sensor,
                                    const sim_signal_config_t *ref_cfg,
                                    const sim_controller_if_t *controller,
                                    const sim_estimator_if_t *estimator,
                                    sim_metrics_handle_t metrics,
                                    const sim_loop_config_t *loop_cfg);

#ifdef __cplusplus
}
#endif
