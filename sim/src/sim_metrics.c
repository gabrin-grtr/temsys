/**
 * @file sim_metrics.c
 * @brief Control and signal-processing metrics evaluator implementation.
 */

#include "sim_metrics.h"
#include <string.h>

struct sim_metrics_t {
    temsys_real_t dt;
    temsys_real_t initial_value;
    temsys_real_t target_value;
    temsys_real_t band_ratio;

    size_t count;
    temsys_real_t iae;
    temsys_real_t itae;
    temsys_real_t max_overshoot;
    temsys_real_t last_unsettled_s;
    temsys_real_t last_y_clean;
    temsys_real_t prev_u;
    bool has_prev_u;
    temsys_real_t control_tv;

    temsys_real_t sq_err_eval;
    temsys_real_t sq_err_meas;
    bool is_initialized;
};

TEMSYS_STATIC_ASSERT(sizeof(((sim_metrics_storage_t *)0)->bytes) >= sizeof(struct sim_metrics_t), sim_metrics_storage_size);

temsys_status_t sim_metrics_init(sim_metrics_storage_t *storage,
                              const sim_metrics_config_t *config,
                              sim_metrics_handle_t *ret_metrics)
{
    if (storage == NULL || config == NULL || ret_metrics == NULL ||
        !TEMSYS_ISFINITE(config->sample_period_s) || config->sample_period_s <= (temsys_real_t)0.0 ||
        !TEMSYS_ISFINITE(config->initial_value) || !TEMSYS_ISFINITE(config->target_value) ||
        !TEMSYS_ISFINITE(config->settling_band_ratio) || config->settling_band_ratio < (temsys_real_t)0.0) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    memset(storage, 0, sizeof(*storage));
    struct sim_metrics_t *m = (struct sim_metrics_t *)(void *)storage->bytes;

    m->dt = config->sample_period_s;
    m->initial_value = config->initial_value;
    m->target_value = config->target_value;
    m->band_ratio = (config->settling_band_ratio == (temsys_real_t)0.0)
                    ? (temsys_real_t)0.02
                    : config->settling_band_ratio;
    m->is_initialized = true;

    *ret_metrics = m;
    return TEMSYS_OK;
}

temsys_status_t sim_metrics_reset(sim_metrics_handle_t metrics)
{
    if (metrics == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!metrics->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    metrics->count = 0u;
    metrics->iae = (temsys_real_t)0.0;
    metrics->itae = (temsys_real_t)0.0;
    metrics->max_overshoot = (temsys_real_t)0.0;
    metrics->last_unsettled_s = (temsys_real_t)0.0;
    metrics->last_y_clean = (temsys_real_t)0.0;
    metrics->prev_u = (temsys_real_t)0.0;
    metrics->has_prev_u = false;
    metrics->control_tv = (temsys_real_t)0.0;
    metrics->sq_err_eval = (temsys_real_t)0.0;
    metrics->sq_err_meas = (temsys_real_t)0.0;

    return TEMSYS_OK;
}

temsys_status_t sim_metrics_update(sim_metrics_handle_t metrics,
                                temsys_real_t reference,
                                temsys_real_t y_clean,
                                temsys_real_t y_meas,
                                temsys_real_t y_eval,
                                temsys_real_t control_u)
{
    if (metrics == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!metrics->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    const temsys_real_t t_s = (temsys_real_t)metrics->count * metrics->dt;

    if (TEMSYS_ISFINITE(reference) && TEMSYS_ISFINITE(y_clean)) {
        const temsys_real_t abs_err = TEMSYS_FABS(reference - y_clean);
        metrics->iae += abs_err * metrics->dt;
        metrics->itae += t_s * abs_err * metrics->dt;
        metrics->last_y_clean = y_clean;

        const temsys_real_t step_span = metrics->target_value - metrics->initial_value;
        const temsys_real_t abs_span = TEMSYS_FABS(step_span);
        if (abs_span > (temsys_real_t)1e-9) {
            const temsys_real_t signed_over = (step_span > (temsys_real_t)0.0)
                                           ? (y_clean - metrics->target_value)
                                           : (metrics->target_value - y_clean);
            if (signed_over > metrics->max_overshoot) {
                metrics->max_overshoot = signed_over;
            }
            if (TEMSYS_FABS(y_clean - metrics->target_value) > (metrics->band_ratio * abs_span)) {
                metrics->last_unsettled_s = t_s;
            }
        }
    }

    if (TEMSYS_ISFINITE(control_u)) {
        if (metrics->has_prev_u) {
            metrics->control_tv += TEMSYS_FABS(control_u - metrics->prev_u);
        }
        metrics->prev_u = control_u;
        metrics->has_prev_u = true;
    }

    if (TEMSYS_ISFINITE(y_clean) && TEMSYS_ISFINITE(y_eval)) {
        const temsys_real_t e_eval = y_eval - y_clean;
        metrics->sq_err_eval += e_eval * e_eval;
    }
    if (TEMSYS_ISFINITE(y_clean) && TEMSYS_ISFINITE(y_meas)) {
        const temsys_real_t e_meas = y_meas - y_clean;
        metrics->sq_err_meas += e_meas * e_meas;
    }

    metrics->count++;
    return TEMSYS_OK;
}

temsys_status_t sim_metrics_get_report(sim_metrics_handle_t metrics, sim_metrics_report_t *out_report)
{
    if (metrics == NULL || out_report == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!metrics->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    memset(out_report, 0, sizeof(*out_report));
    out_report->sample_count = metrics->count;
    out_report->iae = metrics->iae;
    out_report->itae = metrics->itae;
    out_report->settling_time_s = metrics->last_unsettled_s;
    out_report->steady_state_error = TEMSYS_FABS(metrics->target_value - metrics->last_y_clean);
    out_report->control_tv = metrics->control_tv;

    const temsys_real_t abs_span = TEMSYS_FABS(metrics->target_value - metrics->initial_value);
    if (abs_span > (temsys_real_t)1e-9) {
        out_report->overshoot_pct = (metrics->max_overshoot / abs_span) * (temsys_real_t)100.0;
    }

    if (metrics->count > 0u) {
        out_report->rmse = TEMSYS_SQRT(metrics->sq_err_eval / (temsys_real_t)metrics->count);
    }

    if (metrics->sq_err_meas > (temsys_real_t)1e-12 && metrics->sq_err_eval > (temsys_real_t)1e-12) {
        out_report->snr_gain_db = (temsys_real_t)10.0 *
                                  (TEMSYS_LOG(metrics->sq_err_meas / metrics->sq_err_eval) / TEMSYS_LOG((temsys_real_t)10.0));
    }

    return TEMSYS_OK;
}

temsys_status_t sim_csv_write_header(FILE *fp)
{
    if (fp == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    fprintf(fp, "t_s,ref,y_clean,y_meas,u\n");
    return TEMSYS_OK;
}

temsys_status_t sim_csv_write_row(FILE *fp,
                               temsys_real_t t_s,
                               temsys_real_t ref,
                               temsys_real_t y_clean,
                               temsys_real_t y_meas,
                               temsys_real_t u)
{
    if (fp == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    fprintf(fp, "%.6f,%.6f,%.6f,%.6f,%.6f\n",
            (double)t_s, (double)ref, (double)y_clean, (double)y_meas, (double)u);
    return TEMSYS_OK;
}

temsys_status_t sim_metrics_write_json(FILE *fp,
                                       const char *label,
                                       const sim_metrics_report_t *report)
{
    if (fp == NULL || report == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    const char *safe_label = (label != NULL) ? label : "run";
    fprintf(fp,
            "{\"label\":\"%s\",\"sample_count\":%zu,\"iae\":%.6f,\"itae\":%.6f,"
            "\"overshoot_pct\":%.6f,\"settling_time_s\":%.6f,\"steady_state_error\":%.6f,"
            "\"control_tv\":%.6f,\"rmse\":%.6f,\"snr_gain_db\":%.6f}\n",
            safe_label,
            report->sample_count,
            (double)report->iae,
            (double)report->itae,
            (double)report->overshoot_pct,
            (double)report->settling_time_s,
            (double)report->steady_state_error,
            (double)report->control_tv,
            (double)report->rmse,
            (double)report->snr_gain_db);
    return TEMSYS_OK;
}
