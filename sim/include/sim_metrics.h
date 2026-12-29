/**
 * @file sim_metrics.h
 * @brief Control and signal-processing metrics evaluator.
 */

#pragma once

#include "temsys_types.h"
#include <stdio.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    temsys_real_t sample_period_s;     /**< Sampling period [s] (> 0) */
    temsys_real_t initial_value;       /**< Initial plant output before step (default 0) */
    temsys_real_t target_value;        /**< Target step setpoint for overshoot and settling time */
    temsys_real_t settling_band_ratio; /**< Settling tolerance ratio (<= 0 defaults to 0.02 = 2%) */
} sim_metrics_config_t;

#define SIM_METRICS_DEFAULT(dt_s, target_val) \
    {                                         \
        .sample_period_s = (dt_s),            \
        .target_value = (target_val),         \
        .settling_band_ratio = (temsys_real_t)0.02 \
    }

typedef struct {
    size_t sample_count;
    temsys_real_t iae;                /**< Integral of absolute error */
    temsys_real_t itae;               /**< Integral of time-weighted absolute error */
    temsys_real_t overshoot_pct;      /**< Peak overshoot percentage [%] */
    temsys_real_t settling_time_s;    /**< Last time outside settling band [s] */
    temsys_real_t steady_state_error; /**< Final absolute error |target - y_clean| */
    temsys_real_t control_tv;         /**< Total variation sum(|u[k] - u[k-1]|) */
    temsys_real_t rmse;               /**< Root-mean-square error between y_eval and y_clean */
    temsys_real_t snr_gain_db;        /**< Noise reduction gain 10*log10(noise_in / noise_out) [dB] */
} sim_metrics_report_t;

/** @cond INTERNAL */
struct sim_metrics_t {
    size_t count;
    temsys_real_t dt;
    temsys_real_t initial_value;
    temsys_real_t target_value;
    temsys_real_t band_ratio;
    temsys_real_t iae;
    temsys_real_t itae;
    temsys_real_t max_overshoot;
    temsys_real_t last_unsettled_s;
    temsys_real_t last_y_clean;
    temsys_real_t prev_u;
    temsys_real_t control_tv;
    temsys_real_t sq_err_eval;
    temsys_real_t sq_err_meas;
    bool has_prev_u;
    bool is_initialized;
};
/** @endcond */

typedef struct sim_metrics_t sim_metrics_storage_t;
typedef struct sim_metrics_t *sim_metrics_handle_t;
#define SIM_METRICS_STORAGE_BYTES sizeof(sim_metrics_storage_t)

temsys_status_t sim_metrics_init(sim_metrics_storage_t *storage,
                              const sim_metrics_config_t *config,
                              sim_metrics_handle_t *ret_metrics);

temsys_status_t sim_metrics_reset(sim_metrics_handle_t metrics);

/**
 * @brief Update metrics with one simulation step.
 *
 * For closed-loop control, pass y_clean as y_eval.
 * For filter/observer evaluation, pass the filtered/estimated output as y_eval.
 */
temsys_status_t sim_metrics_update(sim_metrics_handle_t metrics,
                                temsys_real_t reference,
                                temsys_real_t y_clean,
                                temsys_real_t y_meas,
                                temsys_real_t y_eval,
                                temsys_real_t control_u);

temsys_status_t sim_metrics_get_report(sim_metrics_handle_t metrics, sim_metrics_report_t *out_report);

/* Optional CSV and JSON helpers for host inspection and CI regression tracking. */
temsys_status_t sim_csv_write_header(FILE *fp);
temsys_status_t sim_csv_write_row(FILE *fp,
                               temsys_real_t t_s,
                               temsys_real_t ref,
                               temsys_real_t y_clean,
                               temsys_real_t y_meas,
                               temsys_real_t u);
temsys_status_t sim_metrics_write_json(FILE *fp,
                                       const char *label,
                                       const sim_metrics_report_t *report);

#ifdef __cplusplus
}
#endif
