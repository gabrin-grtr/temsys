/**
 * @file sim_bridge.h
 * @brief Flat C ABI bridge for external analysis tools and runners.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    int32_t mode;      /* 0 = ALWAYS, 1 = ONCE, 2 = PERIODIC */
    double start_s;
    double duration_s;
    double period_s;
} sim_bridge_schedule_t;

typedef struct {
    /* Simulation horizon */
    double dt_s;
    uint32_t num_samples;

    /* Reference signal: 0 = STEP, 1 = RAMP, 2 = SINE, 3 = CHIRP */
    int32_t signal_type;
    double signal_amp;
    double signal_offset;
    double signal_start_s;
    double signal_freq_hz;

    /* Controller: 0 = PID, 1 = IMC */
    int32_t controller_type;
    double pid_kp;
    double pid_ki;
    double pid_kd;
    double imc_kp;
    double imc_tau_p;
    double imc_tau_c;
    double out_min;
    double out_max;
    double max_rate_per_s;
    double safe_output;

    /* Plant: 0 = FIRST_ORDER, 1 = SECOND_ORDER, 2 = INTEGRATOR */
    int32_t plant_type;
    double plant_gain;
    double plant_tau_s;
    double plant_wn;
    double plant_zeta;
    double plant_deadzone;
    uint32_t plant_delay_samples;
    double plant_disturbance;
    sim_bridge_schedule_t disturbance_schedule;

    /* Sensor */
    uint32_t seed;
    double noise_std;
    double bias;
    double drift_per_s;
    double quantization_step;
    double outlier_magnitude;
    double outlier_prob;
    int32_t enable_non_finite;
    sim_bridge_schedule_t non_finite_schedule;
} sim_bridge_control_req_t;

typedef struct {
    double dt_s;
    uint32_t num_samples;

    /* Signal: 0 = STEP, 1 = RAMP, 2 = SINE, 3 = CHIRP */
    int32_t signal_type;
    double signal_amp;
    double signal_freq_hz;
    double signal_end_freq_hz;

    /* Filter: 0 = LPF (cutoff), 1 = EMA (window), 2 = ABG (direct) */
    int32_t filter_type;
    double lpf_cutoff_hz;
    uint32_t ema_window;
    double abg_alpha;
    double abg_beta;
    double abg_gamma;

    /* Sensor */
    uint32_t seed;
    double noise_std;
    double quantization_step;
    double outlier_magnitude;
    double outlier_prob;
} sim_bridge_filter_req_t;

typedef struct {
    double dt_s;
    uint32_t num_samples;
    double beta;
    double motion_freq_hz;
    double roll_amp_deg;
    double pitch_amp_deg;
    double gyro_noise_rad_s;
    uint32_t seed;
} sim_bridge_attitude_req_t;

typedef struct {
    uint32_t sample_count;
    double iae;
    double itae;
    double overshoot_pct;
    double settling_time_s;
    double steady_state_error;
    double control_tv;
    double rmse;
    double snr_gain_db;
    uint32_t fault_flags;
} sim_bridge_summary_t;

#define SIM_BRIDGE_ABI_VERSION 1u

uint32_t sim_bridge_abi_version(void);

int32_t sim_bridge_run_control(const sim_bridge_control_req_t *req,
                               uint32_t max_samples,
                               double *t_out,
                               double *ref_out,
                               double *y_clean_out,
                               double *y_meas_out,
                               double *u_out,
                               uint32_t *fault_out,
                               sim_bridge_summary_t *summary_out);

int32_t sim_bridge_run_filter(const sim_bridge_filter_req_t *req,
                              uint32_t max_samples,
                              double *t_out,
                              double *y_clean_out,
                              double *y_meas_out,
                              double *y_filt_out,
                              double *vel_out,
                              sim_bridge_summary_t *summary_out);

int32_t sim_bridge_run_attitude(const sim_bridge_attitude_req_t *req,
                                uint32_t max_samples,
                                double *t_out,
                                double *roll_out,
                                double *pitch_out,
                                double *yaw_out);

#ifdef __cplusplus
}
#endif
