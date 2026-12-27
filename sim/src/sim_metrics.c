/**
 * @file sim_metrics.c
 * @brief Online control and DSP performance evaluator implementation.
 */

#include "sim_metrics.h"
#include <string.h>

struct sim_metrics_t {
    csc_real_t dt;
    csc_real_t initial_value;
    csc_real_t target_value;
    csc_real_t band_ratio;

    size_t count;
    csc_real_t iae;
    csc_real_t itae;
    csc_real_t max_overshoot;
    csc_real_t last_unsettled_s;
    csc_real_t last_y_clean;
    csc_real_t prev_u;
    bool has_prev_u;
    csc_real_t control_tv;

    csc_real_t sq_err_eval;
    csc_real_t sq_err_meas;
    bool is_initialized;
};

CSC_STATIC_ASSERT(sizeof(((sim_metrics_storage_t *)0)->bytes) >= sizeof(struct sim_metrics_t), sim_metrics_storage_size);

csc_status_t sim_metrics_init(sim_metrics_storage_t *storage,
                              const sim_metrics_config_t *config,
                              sim_metrics_handle_t *ret_metrics)
{
    if (storage == NULL || config == NULL || ret_metrics == NULL ||
        !CSC_ISFINITE(config->sample_period_s) || config->sample_period_s <= (csc_real_t)0.0 ||
        !CSC_ISFINITE(config->initial_value) || !CSC_ISFINITE(config->target_value) ||
        !CSC_ISFINITE(config->settling_band_ratio) || config->settling_band_ratio < (csc_real_t)0.0) {
        return CSC_ERR_INVALID_ARG;
    }

    memset(storage, 0, sizeof(*storage));
    struct sim_metrics_t *m = (struct sim_metrics_t *)(void *)storage->bytes;

    m->dt = config->sample_period_s;
    m->initial_value = config->initial_value;
    m->target_value = config->target_value;
    m->band_ratio = (config->settling_band_ratio == (csc_real_t)0.0)
                    ? (csc_real_t)0.02
                    : config->settling_band_ratio;
    m->is_initialized = true;

    *ret_metrics = m;
    return CSC_OK;
}

csc_status_t sim_metrics_reset(sim_metrics_handle_t metrics)
{
    if (metrics == NULL) {
        return CSC_ERR_INVALID_ARG;
    }
    if (!metrics->is_initialized) {
        return CSC_ERR_INVALID_STATE;
    }

    metrics->count = 0u;
    metrics->iae = (csc_real_t)0.0;
    metrics->itae = (csc_real_t)0.0;
    metrics->max_overshoot = (csc_real_t)0.0;
    metrics->last_unsettled_s = (csc_real_t)0.0;
    metrics->last_y_clean = (csc_real_t)0.0;
    metrics->prev_u = (csc_real_t)0.0;
    metrics->has_prev_u = false;
    metrics->control_tv = (csc_real_t)0.0;
    metrics->sq_err_eval = (csc_real_t)0.0;
    metrics->sq_err_meas = (csc_real_t)0.0;

    return CSC_OK;
}

csc_status_t sim_metrics_update(sim_metrics_handle_t metrics,
                                csc_real_t reference,
                                csc_real_t y_clean,
                                csc_real_t y_meas,
                                csc_real_t y_eval,
                                csc_real_t control_u)
{
    if (metrics == NULL) {
        return CSC_ERR_INVALID_ARG;
    }
    if (!metrics->is_initialized) {
        return CSC_ERR_INVALID_STATE;
    }

    const csc_real_t t_s = (csc_real_t)metrics->count * metrics->dt;

    if (CSC_ISFINITE(reference) && CSC_ISFINITE(y_clean)) {
        const csc_real_t abs_err = CSC_FABS(reference - y_clean);
        metrics->iae += abs_err * metrics->dt;
        metrics->itae += t_s * abs_err * metrics->dt;
        metrics->last_y_clean = y_clean;

        const csc_real_t step_span = metrics->target_value - metrics->initial_value;
        const csc_real_t abs_span = CSC_FABS(step_span);
        if (abs_span > (csc_real_t)1e-9) {
            const csc_real_t signed_over = (step_span > (csc_real_t)0.0)
                                           ? (y_clean - metrics->target_value)
                                           : (metrics->target_value - y_clean);
            if (signed_over > metrics->max_overshoot) {
                metrics->max_overshoot = signed_over;
            }
            if (CSC_FABS(y_clean - metrics->target_value) > (metrics->band_ratio * abs_span)) {
                metrics->last_unsettled_s = t_s;
            }
        }
    }

    if (CSC_ISFINITE(control_u)) {
        if (metrics->has_prev_u) {
            metrics->control_tv += CSC_FABS(control_u - metrics->prev_u);
        }
        metrics->prev_u = control_u;
        metrics->has_prev_u = true;
    }

    if (CSC_ISFINITE(y_clean) && CSC_ISFINITE(y_eval)) {
        const csc_real_t e_eval = y_eval - y_clean;
        metrics->sq_err_eval += e_eval * e_eval;
    }
    if (CSC_ISFINITE(y_clean) && CSC_ISFINITE(y_meas)) {
        const csc_real_t e_meas = y_meas - y_clean;
        metrics->sq_err_meas += e_meas * e_meas;
    }

    metrics->count++;
    return CSC_OK;
}

csc_status_t sim_metrics_get_report(sim_metrics_handle_t metrics, sim_metrics_report_t *out_report)
{
    if (metrics == NULL || out_report == NULL) {
        return CSC_ERR_INVALID_ARG;
    }
    if (!metrics->is_initialized) {
        return CSC_ERR_INVALID_STATE;
    }

    memset(out_report, 0, sizeof(*out_report));
    out_report->sample_count = metrics->count;
    out_report->iae = metrics->iae;
    out_report->itae = metrics->itae;
    out_report->settling_time_s = metrics->last_unsettled_s;
    out_report->steady_state_error = CSC_FABS(metrics->target_value - metrics->last_y_clean);
    out_report->control_tv = metrics->control_tv;

    const csc_real_t abs_span = CSC_FABS(metrics->target_value - metrics->initial_value);
    if (abs_span > (csc_real_t)1e-9) {
        out_report->overshoot_pct = (metrics->max_overshoot / abs_span) * (csc_real_t)100.0;
    }

    if (metrics->count > 0u) {
        out_report->rmse = CSC_SQRT(metrics->sq_err_eval / (csc_real_t)metrics->count);
    }

    if (metrics->sq_err_meas > (csc_real_t)1e-12 && metrics->sq_err_eval > (csc_real_t)1e-12) {
        out_report->snr_gain_db = (csc_real_t)10.0 *
                                  (CSC_LOG(metrics->sq_err_meas / metrics->sq_err_eval) / CSC_LOG((csc_real_t)10.0));
    }

    return CSC_OK;
}

csc_status_t sim_csv_write_header(FILE *fp)
{
    if (fp == NULL) {
        return CSC_ERR_INVALID_ARG;
    }
    fprintf(fp, "t_s,ref,y_clean,y_meas,u\n");
    return CSC_OK;
}

csc_status_t sim_csv_write_row(FILE *fp,
                               csc_real_t t_s,
                               csc_real_t ref,
                               csc_real_t y_clean,
                               csc_real_t y_meas,
                               csc_real_t u)
{
    if (fp == NULL) {
        return CSC_ERR_INVALID_ARG;
    }
    fprintf(fp, "%.6f,%.6f,%.6f,%.6f,%.6f\n",
            (double)t_s, (double)ref, (double)y_clean, (double)y_meas, (double)u);
    return CSC_OK;
}
