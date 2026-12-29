/**
 * @file sim_bridge.c
 * @brief Flat C ABI bridge connecting simulation and control modules to host tools.
 */

#include "sim_bridge.h"
#include "sim_signal.h"
#include "sim_plant.h"
#include "sim_sensor.h"
#include "sim_metrics.h"
#include "ctrl_pid.h"
#include "ctrl_imc.h"
#include "flt_lpf.h"
#include "flt_ema.h"
#include "flt_abg.h"
#include "att_madgwick.h"
#include <math.h>
#include <string.h>

#if TEMSYS_ENABLE_DYNAMIC_ALLOC
#include <stdlib.h>
#endif

#define BRIDGE_MAX_DELAY 512u

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

typedef struct {
    temsys_real_t delay_buf[BRIDGE_MAX_DELAY];
    sim_plant_storage_t plant_mem;
    sim_sensor_storage_t sensor_mem;
    ctrl_pid_storage_t pid_mem;
    temsys_real_t pid_buf[CTRL_PID_BUFFER_SIZE(1)];
    ctrl_imc_storage_t imc_mem;
    temsys_real_t imc_buf[CTRL_IMC_BUFFER_SIZE(1)];
    sim_metrics_storage_t metrics_mem;
    sim_signal_config_t sig_cfg;
    sim_plant_config_t plant_cfg;
    sim_sensor_config_t sensor_cfg;
    ctrl_pid_config_t pid_cfg;
    ctrl_imc_config_t imc_cfg;
    sim_metrics_config_t metrics_cfg;
    sim_metrics_report_t report;
} bridge_control_ws_t;

typedef struct {
    sim_sensor_storage_t sensor_mem;
    flt_lpf_storage_t lpf_mem;
    temsys_real_t lpf_buf[FLT_LPF_BUFFER_SIZE(1)];
    flt_ema_storage_t ema_mem;
    temsys_real_t ema_buf[FLT_EMA_BUFFER_SIZE(1)];
    flt_abg_storage_t abg_mem;
    temsys_real_t abg_buf[FLT_ABG_BUFFER_SIZE(1)];
    sim_metrics_storage_t metrics_mem;
    sim_signal_config_t sig_cfg;
    sim_sensor_config_t sensor_cfg;
    flt_lpf_config_t lpf_cfg;
    flt_ema_config_t ema_cfg;
    flt_abg_config_t abg_cfg;
    sim_metrics_config_t metrics_cfg;
    sim_metrics_report_t report;
} bridge_filter_ws_t;

typedef struct {
    att_madgwick_storage_t ahrs_mem;
    sim_sensor_storage_t gx_noise_mem;
    att_madgwick_config_t ahrs_cfg;
    sim_sensor_config_t n_cfg;
} bridge_attitude_ws_t;

#if !TEMSYS_ENABLE_DYNAMIC_ALLOC
typedef union {
    bridge_control_ws_t control;
    bridge_filter_ws_t filter;
    bridge_attitude_ws_t attitude;
} bridge_static_ws_t;

static bridge_static_ws_t g_bridge_ws;
#endif

static void *bridge_ws_acquire(size_t size)
{
#if TEMSYS_ENABLE_DYNAMIC_ALLOC
    return calloc(1u, size);
#else
    memset(&g_bridge_ws, 0, size);
    return &g_bridge_ws;
#endif
}

static void bridge_ws_release(void *ws)
{
#if TEMSYS_ENABLE_DYNAMIC_ALLOC
    free(ws);
#else
    (void)ws;
#endif
}

uint32_t sim_bridge_abi_version(void)
{
    return SIM_BRIDGE_ABI_VERSION;
}

static sim_schedule_t to_schedule(const sim_bridge_schedule_t *src)
{
    sim_schedule_t s = {
        .mode = (sim_schedule_mode_t)src->mode,
        .start_s = (temsys_real_t)src->start_s,
        .duration_s = (temsys_real_t)src->duration_s,
        .period_s = (temsys_real_t)src->period_s
    };
    return s;
}

static void fill_summary(const sim_metrics_report_t *rep, uint32_t faults, sim_bridge_summary_t *out)
{
    out->sample_count = (uint32_t)rep->sample_count;
    out->iae = (double)rep->iae;
    out->itae = (double)rep->itae;
    out->overshoot_pct = (double)rep->overshoot_pct;
    out->settling_time_s = (double)rep->settling_time_s;
    out->steady_state_error = (double)rep->steady_state_error;
    out->control_tv = (double)rep->control_tv;
    out->rmse = (double)rep->rmse;
    out->snr_gain_db = (double)rep->snr_gain_db;
    out->fault_flags = faults;
}

int32_t sim_bridge_run_control(const sim_bridge_control_req_t *req,
                               uint32_t max_samples,
                               double *t_out,
                               double *ref_out,
                               double *y_clean_out,
                               double *y_meas_out,
                               double *u_out,
                               uint32_t *fault_out,
                               sim_bridge_summary_t *summary_out)
{
    if (req == NULL || t_out == NULL || ref_out == NULL || y_clean_out == NULL ||
        y_meas_out == NULL || u_out == NULL || fault_out == NULL || summary_out == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    const uint32_t n = (req->num_samples < max_samples) ? req->num_samples : max_samples;
    if (n == 0u || req->plant_delay_samples > BRIDGE_MAX_DELAY) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    const temsys_real_t dt = (temsys_real_t)req->dt_s;

    bridge_control_ws_t *ws = (bridge_control_ws_t *)bridge_ws_acquire(sizeof(*ws));
    if (ws == NULL) {
        return TEMSYS_ERR_NO_MEM;
    }

    ws->sig_cfg = (sim_signal_config_t){
        .type = (sim_signal_type_t)req->signal_type,
        .sample_period_s = dt,
        .amplitude = (temsys_real_t)req->signal_amp,
        .offset = (temsys_real_t)req->signal_offset,
        .start_s = (temsys_real_t)req->signal_start_s,
        .freq_hz = (temsys_real_t)req->signal_freq_hz
    };
    if (sim_signal_validate(&ws->sig_cfg) != TEMSYS_OK) {
        bridge_ws_release(ws);
        return TEMSYS_ERR_INVALID_ARG;
    }

    sim_plant_handle_t plant = NULL;
    ws->plant_cfg = (sim_plant_config_t){
        .type = (sim_plant_type_t)req->plant_type,
        .sample_period_s = dt,
        .gain = (temsys_real_t)req->plant_gain,
        .tau_s = (temsys_real_t)req->plant_tau_s,
        .natural_freq_rad_s = (temsys_real_t)req->plant_wn,
        .damping_ratio = (temsys_real_t)req->plant_zeta,
        .u_min = (temsys_real_t)req->out_min,
        .u_max = (temsys_real_t)req->out_max,
        .deadzone = (temsys_real_t)req->plant_deadzone,
        .delay_samples = req->plant_delay_samples,
        .delay_buffer = (req->plant_delay_samples > 0u) ? ws->delay_buf : NULL,
        .disturbance = (temsys_real_t)req->plant_disturbance,
        .disturbance_schedule = to_schedule(&req->disturbance_schedule)
    };
    temsys_status_t st = sim_plant_init(&ws->plant_mem, &ws->plant_cfg, &plant);
    if (st != TEMSYS_OK) {
        bridge_ws_release(ws);
        return st;
    }

    sim_sensor_handle_t sensor = NULL;
    ws->sensor_cfg = (sim_sensor_config_t){
        .sample_period_s = dt,
        .seed = req->seed,
        .noise_std = (temsys_real_t)req->noise_std,
        .bias = (temsys_real_t)req->bias,
        .drift_per_s = (temsys_real_t)req->drift_per_s,
        .quantization_step = (temsys_real_t)req->quantization_step,
        .outlier_magnitude = (temsys_real_t)req->outlier_magnitude,
        .outlier_prob = (temsys_real_t)req->outlier_prob,
        .enable_non_finite = (req->enable_non_finite != 0),
        .non_finite_schedule = to_schedule(&req->non_finite_schedule)
    };
    st = sim_sensor_init(&ws->sensor_mem, &ws->sensor_cfg, &sensor);
    if (st != TEMSYS_OK) {
        bridge_ws_release(ws);
        return st;
    }

    ctrl_pid_handle_t pid = NULL;
    ctrl_imc_handle_t imc = NULL;
    if (req->controller_type == 0) {
        ws->pid_cfg = (ctrl_pid_config_t){
            .dim = 1u,
            .sample_period_s = dt,
            .kp = (temsys_real_t)req->pid_kp,
            .ki = (temsys_real_t)req->pid_ki,
            .kd = (temsys_real_t)req->pid_kd,
            .out_min = (temsys_real_t)req->out_min,
            .out_max = (temsys_real_t)req->out_max,
            .max_rate_per_s = (temsys_real_t)req->max_rate_per_s,
            .safe_output = (temsys_real_t)req->safe_output,
            .memory_buffer = ws->pid_buf
        };
        st = ctrl_pid_init(&ws->pid_mem, &ws->pid_cfg, &pid);
    } else {
        ws->imc_cfg = (ctrl_imc_config_t){
            .dim = 1u,
            .sample_period_s = dt,
            .plant_gain = (temsys_real_t)req->imc_kp,
            .plant_time_constant_s = (temsys_real_t)req->imc_tau_p,
            .control_time_constant_s = (temsys_real_t)req->imc_tau_c,
            .out_min = (temsys_real_t)req->out_min,
            .out_max = (temsys_real_t)req->out_max,
            .max_rate_per_s = (temsys_real_t)req->max_rate_per_s,
            .safe_output = (temsys_real_t)req->safe_output,
            .memory_buffer = ws->imc_buf
        };
        st = ctrl_imc_init(&ws->imc_mem, &ws->imc_cfg, &imc);
    }
    if (st != TEMSYS_OK) {
        bridge_ws_release(ws);
        return st;
    }

    sim_metrics_handle_t metrics = NULL;
    ws->metrics_cfg = (sim_metrics_config_t){
        .sample_period_s = dt,
        .initial_value = (temsys_real_t)req->signal_offset,
        .target_value = (temsys_real_t)(req->signal_offset + req->signal_amp),
        .settling_band_ratio = (temsys_real_t)0.02
    };
    st = sim_metrics_init(&ws->metrics_mem, &ws->metrics_cfg, &metrics);
    if (st != TEMSYS_OK) {
        bridge_ws_release(ws);
        return st;
    }

    temsys_real_t y_clean = (temsys_real_t)0.0;
    uint32_t cumulative_faults = 0u;

    for (uint32_t k = 0u; k < n; ++k) {
        const temsys_real_t ref = sim_signal_sample(&ws->sig_cfg, k);
        temsys_real_t y_meas = (temsys_real_t)0.0;
        temsys_real_t u = (temsys_real_t)0.0;
        temsys_fault_flags_t step_flags = TEMSYS_FAULT_NONE;

        sim_sensor_apply(sensor, y_clean, &y_meas);

        if (req->controller_type == 0) {
            ctrl_pid_process_scalar(pid, ref, y_meas, (temsys_real_t)0.0, NULL, &u);
            ctrl_pid_get_fault_flags(pid, &step_flags);
        } else {
            ctrl_imc_process_scalar(imc, ref, y_meas, &u);
            ctrl_imc_get_fault_flags(imc, &step_flags);
        }

        sim_plant_step(plant, u, &y_clean);
        sim_metrics_update(metrics, ref, y_clean, y_meas, y_clean, u);

        cumulative_faults |= step_flags;
        t_out[k] = (double)k * req->dt_s;
        ref_out[k] = (double)ref;
        y_clean_out[k] = (double)y_clean;
        y_meas_out[k] = isfinite((double)y_meas) ? (double)y_meas : (double)NAN;
        u_out[k] = (double)u;
        fault_out[k] = step_flags;
    }

    sim_metrics_get_report(metrics, &ws->report);
    fill_summary(&ws->report, cumulative_faults, summary_out);
    bridge_ws_release(ws);
    return TEMSYS_OK;
}

int32_t sim_bridge_run_filter(const sim_bridge_filter_req_t *req,
                              uint32_t max_samples,
                              double *t_out,
                              double *y_clean_out,
                              double *y_meas_out,
                              double *y_filt_out,
                              double *vel_out,
                              sim_bridge_summary_t *summary_out)
{
    if (req == NULL || t_out == NULL || y_clean_out == NULL || y_meas_out == NULL ||
        y_filt_out == NULL || vel_out == NULL || summary_out == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    const uint32_t n = (req->num_samples < max_samples) ? req->num_samples : max_samples;
    if (n == 0u) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    const temsys_real_t dt = (temsys_real_t)req->dt_s;
    const temsys_real_t total_s = (temsys_real_t)n * dt;

    bridge_filter_ws_t *ws = (bridge_filter_ws_t *)bridge_ws_acquire(sizeof(*ws));
    if (ws == NULL) {
        return TEMSYS_ERR_NO_MEM;
    }

    ws->sig_cfg = (sim_signal_config_t){
        .type = (sim_signal_type_t)req->signal_type,
        .sample_period_s = dt,
        .amplitude = (temsys_real_t)req->signal_amp,
        .freq_hz = (temsys_real_t)req->signal_freq_hz,
        .end_freq_hz = (temsys_real_t)req->signal_end_freq_hz,
        .duration_s = total_s
    };
    if (sim_signal_validate(&ws->sig_cfg) != TEMSYS_OK) {
        bridge_ws_release(ws);
        return TEMSYS_ERR_INVALID_ARG;
    }

    sim_sensor_handle_t sensor = NULL;
    ws->sensor_cfg = (sim_sensor_config_t){
        .sample_period_s = dt,
        .seed = req->seed,
        .noise_std = (temsys_real_t)req->noise_std,
        .quantization_step = (temsys_real_t)req->quantization_step,
        .outlier_magnitude = (temsys_real_t)req->outlier_magnitude,
        .outlier_prob = (temsys_real_t)req->outlier_prob
    };
    temsys_status_t st = sim_sensor_init(&ws->sensor_mem, &ws->sensor_cfg, &sensor);
    if (st != TEMSYS_OK) {
        bridge_ws_release(ws);
        return st;
    }

    flt_lpf_handle_t lpf = NULL;
    flt_ema_handle_t ema = NULL;
    flt_abg_handle_t abg = NULL;

    if (req->filter_type == 0) {
        ws->lpf_cfg = (flt_lpf_config_t)FLT_LPF_CONFIG_CUTOFF(1u, (temsys_real_t)req->lpf_cutoff_hz, dt, ws->lpf_buf);
        st = flt_lpf_init(&ws->lpf_mem, &ws->lpf_cfg, &lpf);
    } else if (req->filter_type == 1) {
        ws->ema_cfg = (flt_ema_config_t)FLT_EMA_CONFIG_WINDOW(1u, req->ema_window, ws->ema_buf);
        st = flt_ema_init(&ws->ema_mem, &ws->ema_cfg, &ema);
    } else {
        ws->abg_cfg = (flt_abg_config_t)FLT_ABG_CONFIG_DEFAULT(1u, dt,
                                                               (temsys_real_t)req->abg_alpha,
                                                               (temsys_real_t)req->abg_beta,
                                                               (temsys_real_t)req->abg_gamma,
                                                               ws->abg_buf);
        st = flt_abg_init(&ws->abg_mem, &ws->abg_cfg, &abg);
    }
    if (st != TEMSYS_OK) {
        bridge_ws_release(ws);
        return st;
    }

    sim_metrics_handle_t metrics = NULL;
    ws->metrics_cfg = (sim_metrics_config_t)SIM_METRICS_DEFAULT(dt, (temsys_real_t)0.0);
    sim_metrics_init(&ws->metrics_mem, &ws->metrics_cfg, &metrics);

    for (uint32_t k = 0u; k < n; ++k) {
        const temsys_real_t y_clean = sim_signal_sample(&ws->sig_cfg, k);
        temsys_real_t y_meas = (temsys_real_t)0.0;
        temsys_real_t y_filt = (temsys_real_t)0.0;
        temsys_real_t vel = (temsys_real_t)0.0;

        sim_sensor_apply(sensor, y_clean, &y_meas);

        if (req->filter_type == 0) {
            flt_lpf_process_scalar(lpf, y_meas, &y_filt);
        } else if (req->filter_type == 1) {
            flt_ema_process_scalar(ema, y_meas, &y_filt);
        } else {
            flt_abg_output_scalar_t abg_out = {0};
            flt_abg_process_scalar(abg, y_meas, &abg_out);
            y_filt = abg_out.position;
            vel = abg_out.velocity;
        }

        sim_metrics_update(metrics, y_clean, y_clean, y_meas, y_filt, (temsys_real_t)0.0);

        t_out[k] = (double)k * req->dt_s;
        y_clean_out[k] = (double)y_clean;
        y_meas_out[k] = (double)y_meas;
        y_filt_out[k] = (double)y_filt;
        vel_out[k] = (double)vel;
    }

    sim_metrics_get_report(metrics, &ws->report);
    fill_summary(&ws->report, 0u, summary_out);
    bridge_ws_release(ws);
    return TEMSYS_OK;
}

int32_t sim_bridge_run_attitude(const sim_bridge_attitude_req_t *req,
                                uint32_t max_samples,
                                double *t_out,
                                double *roll_out,
                                double *pitch_out,
                                double *yaw_out)
{
    if (req == NULL || t_out == NULL || roll_out == NULL || pitch_out == NULL || yaw_out == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    const uint32_t n = (req->num_samples < max_samples) ? req->num_samples : max_samples;
    if (n == 0u || req->dt_s <= 0.0) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    bridge_attitude_ws_t *ws = (bridge_attitude_ws_t *)bridge_ws_acquire(sizeof(*ws));
    if (ws == NULL) {
        return TEMSYS_ERR_NO_MEM;
    }

    att_madgwick_handle_t ahrs = NULL;
    ws->ahrs_cfg = (att_madgwick_config_t)ATT_MADGWICK_CONFIG_DEFAULT((temsys_real_t)req->dt_s);
    ws->ahrs_cfg.beta = (temsys_real_t)req->beta;
    if (att_madgwick_init(&ws->ahrs_mem, &ws->ahrs_cfg, &ahrs) != TEMSYS_OK) {
        bridge_ws_release(ws);
        return TEMSYS_ERR_INVALID_ARG;
    }

    sim_sensor_handle_t gx_noise = NULL;
    ws->n_cfg = (sim_sensor_config_t)SIM_SENSOR_DEFAULT((temsys_real_t)req->dt_s, req->seed);
    ws->n_cfg.noise_std = (temsys_real_t)req->gyro_noise_rad_s;
    sim_sensor_init(&ws->gx_noise_mem, &ws->n_cfg, &gx_noise);

    const double w = 2.0 * M_PI * req->motion_freq_hz;
    const double roll_amp_rad = req->roll_amp_deg * (M_PI / 180.0);
    const double pitch_amp_rad = req->pitch_amp_deg * (M_PI / 180.0);

    for (uint32_t k = 0u; k < n; ++k) {
        const double t = (double)k * req->dt_s;
        const double roll_true = roll_amp_rad * sin(w * t);
        const double pitch_true = pitch_amp_rad * cos(w * t);
        const double gx_clean = roll_amp_rad * w * cos(w * t);
        const double gy_clean = -pitch_amp_rad * w * sin(w * t);

        temsys_real_t gx_meas = (temsys_real_t)gx_clean;
        if (req->gyro_noise_rad_s > 0.0) {
            sim_sensor_apply(gx_noise, (temsys_real_t)gx_clean, &gx_meas);
        }

        const temsys_real_t ax = (temsys_real_t)(-9.81 * sin(pitch_true));
        const temsys_real_t ay = (temsys_real_t)(9.81 * sin(roll_true) * cos(pitch_true));
        const temsys_real_t az = (temsys_real_t)(9.81 * cos(roll_true) * cos(pitch_true));

        att_madgwick_update_6dof(ahrs, gx_meas, (temsys_real_t)gy_clean, (temsys_real_t)0.0, ax, ay, az);

        att_euler_t euler = {0};
        att_madgwick_get_euler_deg(ahrs, &euler);

        t_out[k] = t;
        roll_out[k] = (double)euler.roll;
        pitch_out[k] = (double)euler.pitch;
        yaw_out[k] = (double)euler.yaw;
    }

    bridge_ws_release(ws);
    return TEMSYS_OK;
}
