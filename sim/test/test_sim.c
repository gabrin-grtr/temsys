/**
 * @file test_sim.c
 * @brief Unit tests for sim module and SIL closed-loop benchmarks.
 */

#include <stdio.h>
#include <assert.h>
#include <math.h>
#include "sim_signal.h"
#include "sim_plant.h"
#include "sim_sensor.h"
#include "sim_metrics.h"
#include "sim_rls.h"
#include "sim_interface.h"
#include "ctrl_autotune.h"
#include "ctrl_pid.h"
#include "ctrl_imc.h"
#include "ctrl_dtc.h"
#include "ctrl_ramp.h"
#include "ctrl_leadlag.h"
#include "ctrl_onoff.h"
#include "flt_biquad.h"
#include "flt_complementary.h"
#include "flt_diff.h"
#include "flt_lpf.h"
#include "flt_median.h"
#include "flt_notch.h"
#include "obs_ekf.h"
#include "obs_kalman.h"
#include "att_mahony.h"
#include "sig_spectral.h"

static void test_schedule_modes(void)
{
    const sim_schedule_t always = { .mode = SIM_SCHEDULE_ALWAYS, .start_s = 0.5f };
    assert(!sim_schedule_active(&always, 0.49f));
    assert(sim_schedule_active(&always, 0.50f));
    assert(sim_schedule_active(&always, 100.0f));

    const sim_schedule_t once = { .mode = SIM_SCHEDULE_ONCE, .start_s = 1.0f, .duration_s = 0.5f };
    assert(!sim_schedule_active(&once, 0.99f));
    assert(sim_schedule_active(&once, 1.00f));
    assert(sim_schedule_active(&once, 1.49f));
    assert(!sim_schedule_active(&once, 1.50f));

    const sim_schedule_t periodic = { .mode = SIM_SCHEDULE_PERIODIC, .start_s = 1.0f, .duration_s = 0.2f, .period_s = 1.0f };
    assert(!sim_schedule_active(&periodic, 0.5f));
    assert(sim_schedule_active(&periodic, 1.05f));
    assert(!sim_schedule_active(&periodic, 1.30f));
    assert(sim_schedule_active(&periodic, 2.05f));

    printf("PASS  test_schedule_modes\n");
}

static void test_signal_generator(void)
{
    const sim_signal_config_t step = SIM_SIGNAL_DEFAULT_STEP(0.01f, 5.0f);
    assert(sim_signal_validate(&step) == TEMSYS_OK);
    assert(TEMSYS_FABS(sim_signal_sample(&step, 0u) - (temsys_real_t)5.0) < (temsys_real_t)1e-5);

    sim_signal_config_t chirp = {
        .type = SIM_SIGNAL_CHIRP,
        .sample_period_s = 0.001f,
        .amplitude = 2.0f,
        .freq_hz = 1.0f,
        .end_freq_hz = 20.0f,
        .duration_s = 1.0f
    };
    assert(sim_signal_validate(&chirp) == TEMSYS_OK);
    assert(TEMSYS_FABS(sim_signal_sample(&chirp, 0u)) < (temsys_real_t)1e-5);

    printf("PASS  test_signal_generator\n");
}

static void test_plant_models_and_delay(void)
{
    sim_plant_storage_t storage;
    sim_plant_handle_t plant = NULL;
    temsys_real_t delay_buf[5] = {0};

    sim_plant_config_t cfg = SIM_PLANT_DEFAULT_FOPDT(0.01f, 2.0f, 0.2f, 5u, delay_buf);
    cfg.deadzone = 0.1f;
    assert(sim_plant_init(&storage, &cfg, &plant) == TEMSYS_OK);

    temsys_real_t y = 0.0f;
    /* First 5 steps must output 0 due to 5-sample transport delay. */
    for (size_t k = 0u; k < 5u; ++k) {
        assert(sim_plant_step(plant, 1.1f, &y) == TEMSYS_OK);
        assert(TEMSYS_FABS(y) < (temsys_real_t)1e-6);
    }

    /* Deadzone reduces 1.1 -> 1.0 effective input, steady state = 2.0 * 1.0 = 2.0. */
    for (size_t k = 0u; k < 200u; ++k) {
        assert(sim_plant_step(plant, 1.1f, &y) == TEMSYS_OK);
    }
    assert(TEMSYS_FABS(y - (temsys_real_t)2.0) < (temsys_real_t)1e-3);

    /* Second-order underdamped plant exhibits overshoot > 1.0 for unit step. */
    sim_plant_config_t sopdt = SIM_PLANT_DEFAULT_SOPDT(0.01f, 1.0f, 10.0f, 0.2f);
    assert(sim_plant_init(&storage, &sopdt, &plant) == TEMSYS_OK);
    temsys_real_t peak = 0.0f;
    for (size_t k = 0u; k < 200u; ++k) {
        assert(sim_plant_step(plant, 1.0f, &y) == TEMSYS_OK);
        if (y > peak) {
            peak = y;
        }
    }
    assert(peak > (temsys_real_t)1.3);

    /* Discrete IIR (first-order equivalent y[k] = 0.5*u[k] + 0.5*y[k-1]). */
    const temsys_real_t b[1] = { 0.5f };
    const temsys_real_t a[1] = { -0.5f };
    temsys_real_t iir_buf[2] = {0};
    sim_plant_config_t iir_cfg = {
        .type = SIM_PLANT_DISCRETE_IIR,
        .sample_period_s = 0.01f,
        .b_coeffs = b,
        .num_b = 1u,
        .a_coeffs = a,
        .num_a = 1u,
        .iir_state_buf = iir_buf
    };
    assert(sim_plant_init(&storage, &iir_cfg, &plant) == TEMSYS_OK);
    assert(sim_plant_step(plant, 2.0f, &y) == TEMSYS_OK);
    assert(TEMSYS_FABS(y - (temsys_real_t)1.0) < (temsys_real_t)1e-5);

    printf("PASS  test_plant_models_and_delay\n");
}

static void test_sensor_noise_quantization_and_faults(void)
{
    sim_sensor_storage_t s1_mem, s2_mem;
    sim_sensor_handle_t s1 = NULL, s2 = NULL;

    sim_sensor_config_t cfg = SIM_SENSOR_DEFAULT(0.01f, 42u);
    cfg.noise_std = 0.05f;
    cfg.quantization_step = 0.01f;
    cfg.enable_scheduled_outlier = true;
    cfg.outlier_magnitude = 10.0f;
    cfg.outlier_schedule = (sim_schedule_t){ .mode = SIM_SCHEDULE_ONCE, .start_s = 0.045f, .duration_s = 0.01f };
    cfg.enable_non_finite = true;
    cfg.non_finite_schedule = (sim_schedule_t){ .mode = SIM_SCHEDULE_ONCE, .start_s = 0.095f, .duration_s = 0.01f };

    assert(sim_sensor_init(&s1_mem, &cfg, &s1) == TEMSYS_OK);
    assert(sim_sensor_init(&s2_mem, &cfg, &s2) == TEMSYS_OK);

    for (size_t k = 0u; k < 15u; ++k) {
        temsys_real_t m1 = 0.0f, m2 = 0.0f;
        assert(sim_sensor_apply(s1, 1.0f, &m1) == TEMSYS_OK);
        assert(sim_sensor_apply(s2, 1.0f, &m2) == TEMSYS_OK);

        if (k == 10u) {
            assert(!TEMSYS_ISFINITE(m1) && !TEMSYS_ISFINITE(m2));
        } else {
            assert(TEMSYS_FABS(m1 - m2) < (temsys_real_t)1e-6);
            if (k == 5u) {
                assert(m1 > (temsys_real_t)9.0);
            }
        }
    }

    printf("PASS  test_sensor_noise_quantization_and_faults\n");
}

static void test_sil_closed_loop_pid_and_imc(void)
{
    const temsys_real_t dt = 0.01f;

    /* Plant: G(s) = 2 / (0.5*s + 1), with scheduled load disturbance at t = 2.0..2.3 s */
    sim_plant_storage_t plant_mem;
    sim_plant_handle_t plant = NULL;
    sim_plant_config_t plant_cfg = SIM_PLANT_DEFAULT_FOPDT(dt, 2.0f, 0.5f, 0u, NULL);
    plant_cfg.u_min = -10.0f;
    plant_cfg.u_max = 10.0f;
    plant_cfg.disturbance = -1.5f;
    plant_cfg.disturbance_schedule = (sim_schedule_t){ .mode = SIM_SCHEDULE_ONCE, .start_s = 2.0f, .duration_s = 0.3f };

    /* Sensor: clean except one NaN fault at t = 1.5 s to verify safe controller handling */
    sim_sensor_storage_t sensor_mem;
    sim_sensor_handle_t sensor = NULL;
    sim_sensor_config_t sensor_cfg = SIM_SENSOR_DEFAULT(dt, 1u);
#if TEMSYS_ENABLE_SAFETY_CHECKS
    sensor_cfg.enable_non_finite = true;
    sensor_cfg.non_finite_schedule = (sim_schedule_t){ .mode = SIM_SCHEDULE_ONCE, .start_s = 1.495f, .duration_s = 0.01f };
#endif

    /* IMC controller matching plant parameters */
    ctrl_imc_storage_t imc_mem;
    temsys_real_t imc_buf[CTRL_IMC_BUFFER_SIZE(1)];
    ctrl_imc_handle_t imc = NULL;
    ctrl_imc_config_t imc_cfg = CTRL_IMC_CONFIG_DEFAULT(1u, dt, 2.0f, 0.5f, 0.15f, imc_buf);
    imc_cfg.out_min = -10.0f;
    imc_cfg.out_max = 10.0f;

    sim_metrics_storage_t metrics_mem;
    sim_metrics_handle_t metrics = NULL;
    sim_metrics_config_t metrics_cfg = SIM_METRICS_DEFAULT(dt, 4.0f);

    assert(sim_plant_init(&plant_mem, &plant_cfg, &plant) == TEMSYS_OK);
    assert(sim_sensor_init(&sensor_mem, &sensor_cfg, &sensor) == TEMSYS_OK);
    assert(ctrl_imc_init(&imc_mem, &imc_cfg, &imc) == TEMSYS_OK);
    assert(sim_metrics_init(&metrics_mem, &metrics_cfg, &metrics) == TEMSYS_OK);

    temsys_real_t y_clean = 0.0f;
    temsys_real_t u = 0.0f;
    for (size_t k = 0u; k < 400u; ++k) {
        temsys_real_t y_meas = 0.0f;
        assert(sim_sensor_apply(sensor, y_clean, &y_meas) == TEMSYS_OK);

        const temsys_status_t st = ctrl_imc_process_scalar(imc, 4.0f, y_meas, &u);
#if TEMSYS_ENABLE_SAFETY_CHECKS
        if (k == 150u) {
            assert(st == TEMSYS_ERR_NON_FINITE);
            assert(TEMSYS_FABS(u) < (temsys_real_t)1e-6);
        } else {
            assert(st == TEMSYS_OK);
        }
#else
        assert(st == TEMSYS_OK);
#endif

        assert(sim_plant_step(plant, u, &y_clean) == TEMSYS_OK);
        assert(sim_metrics_update(metrics, 4.0f, y_clean, y_meas, y_clean, u) == TEMSYS_OK);
    }

    sim_metrics_report_t report;
    assert(sim_metrics_get_report(metrics, &report) == TEMSYS_OK);
    assert(report.steady_state_error < (temsys_real_t)0.05);
    assert(report.overshoot_pct < (temsys_real_t)5.0);
    assert(report.iae > (temsys_real_t)0.0);

    printf("PASS  test_sil_closed_loop_pid_and_imc                  \xe2\x94\x82 IAE=%.3f, SSE=%.4f, TV=%.3f\n",
           (double)report.iae, (double)report.steady_state_error, (double)report.control_tv);
}

static void test_sil_flt_lpf_snr_gain(void)
{
    const temsys_real_t dt = 0.005f;
    const sim_signal_config_t sig = SIM_SIGNAL_DEFAULT_SINE(dt, 1.0f, 1.0f);

    sim_sensor_storage_t sensor_mem;
    sim_sensor_handle_t sensor = NULL;
    sim_sensor_config_t sensor_cfg = SIM_SENSOR_DEFAULT(dt, 123u);
    sensor_cfg.noise_std = 0.25f;

    flt_lpf_storage_t lpf_mem;
    temsys_real_t lpf_buf[FLT_LPF_BUFFER_SIZE(1)];
    flt_lpf_handle_t lpf = NULL;
    flt_lpf_config_t lpf_cfg = FLT_LPF_CONFIG_CUTOFF(1u, 5.0f, dt, lpf_buf);

    sim_metrics_storage_t metrics_mem;
    sim_metrics_handle_t metrics = NULL;
    sim_metrics_config_t metrics_cfg = SIM_METRICS_DEFAULT(dt, 0.0f);

    assert(sim_sensor_init(&sensor_mem, &sensor_cfg, &sensor) == TEMSYS_OK);
    assert(flt_lpf_init(&lpf_mem, &lpf_cfg, &lpf) == TEMSYS_OK);
    assert(sim_metrics_init(&metrics_mem, &metrics_cfg, &metrics) == TEMSYS_OK);

    for (size_t k = 0u; k < 400u; ++k) {
        const temsys_real_t y_clean = sim_signal_sample(&sig, k);
        temsys_real_t y_meas = 0.0f;
        temsys_real_t y_filt = 0.0f;

        assert(sim_sensor_apply(sensor, y_clean, &y_meas) == TEMSYS_OK);
        assert(flt_lpf_process_scalar(lpf, y_meas, &y_filt) == TEMSYS_OK);
        assert(sim_metrics_update(metrics, y_clean, y_clean, y_meas, y_filt, 0.0f) == TEMSYS_OK);
    }

    sim_metrics_report_t report;
    assert(sim_metrics_get_report(metrics, &report) == TEMSYS_OK);
    assert(report.snr_gain_db > (temsys_real_t)3.0);

    printf("PASS  test_sil_flt_lpf_snr_gain                         \xe2\x94\x82 RMSE=%.4f, SNR_gain=%.2f dB\n",
           (double)report.rmse, (double)report.snr_gain_db);
}

static void test_sim_rls_identification(void)
{
    const temsys_real_t dt = 0.02f;
    const temsys_real_t kp = 2.0f;
    const temsys_real_t tau = 0.25f;
    const temsys_real_t a_true = TEMSYS_EXP(-dt / tau);
    const temsys_real_t b_true = kp * ((temsys_real_t)1.0 - a_true);

    sim_plant_storage_t plant_mem;
    sim_plant_handle_t plant = NULL;
    sim_plant_config_t plant_cfg = SIM_PLANT_DEFAULT_FOPDT(dt, kp, tau, 0u, NULL);
    assert(sim_plant_init(&plant_mem, &plant_cfg, &plant) == TEMSYS_OK);

    sim_rls_t rls;
    assert(sim_rls_init(&rls, 2u, 0.99f, 100.0f) == TEMSYS_OK);

    temsys_real_t y_prev = 0.0f;
    for (size_t k = 0u; k < 150u; ++k) {
        const temsys_real_t u = ((k % 20u) < 10u) ? 1.5f : -0.5f;
        temsys_real_t y = 0.0f;
        assert(sim_plant_step(plant, u, &y) == TEMSYS_OK);
        const temsys_real_t phi[2] = { y_prev, u };
        assert(sim_rls_update(&rls, phi, y) == TEMSYS_OK);
        y_prev = y;
    }

    temsys_real_t theta[2] = { 0 };
    assert(sim_rls_get_params(&rls, theta) == TEMSYS_OK);
    assert((float)TEMSYS_FABS(theta[0] - a_true) < 1e-2f);
    assert((float)TEMSYS_FABS(theta[1] - b_true) < 1e-2f);
    printf("PASS  test_sim_rls_identification                       \xe2\x94\x82 a=%.4f vs %.4f, b=%.4f vs %.4f\n",
           (double)theta[0], (double)a_true, (double)theta[1], (double)b_true);
}

static void test_sil_median_and_kalman_against_outliers(void)
{
    const temsys_real_t dt = 0.02f;
    sim_sensor_storage_t sens_mem;
    sim_sensor_handle_t sens = NULL;
    sim_sensor_config_t sens_cfg = SIM_SENSOR_DEFAULT(dt, 77u);
    sens_cfg.noise_std = 0.05f;
    sens_cfg.outlier_prob = 0.08f;
    sens_cfg.outlier_magnitude = 12.0f;
    assert(sim_sensor_init(&sens_mem, &sens_cfg, &sens) == TEMSYS_OK);

    flt_median_storage_t med_mem;
    temsys_real_t med_buf[FLT_MEDIAN_BUFFER_SIZE(1, 5)];
    flt_median_handle_t med = NULL;
    const flt_median_config_t med_cfg = { .dim = 1u, .window_size = 5u, .memory_buffer = med_buf };
    assert(flt_median_init(&med_mem, &med_cfg, &med) == TEMSYS_OK);

    obs_kalman_storage_t kf_mem;
    obs_kalman_handle_t kf = NULL;
    const obs_kalman_config_t kf_cfg = {
        .model = OBS_KALMAN_MODEL_CV, .process_noise = 0.1f, .initial_cov = 5.0f, .gate_sigma = 4.0f
    };
    assert(obs_kalman_init(&kf_mem, &kf_cfg, &kf) == TEMSYS_OK);

    temsys_real_t truth = 0.0f;
    for (size_t k = 1u; k <= 150u; ++k) {
        truth = (temsys_real_t)1.2 * ((temsys_real_t)k * dt);
        temsys_real_t y_noisy = 0.0f;
        temsys_real_t y_med = 0.0f;
        assert(sim_sensor_apply(sens, truth, &y_noisy) == TEMSYS_OK);
        assert(flt_median_process_scalar(med, y_noisy, &y_med) == TEMSYS_OK);
        assert(obs_kalman_predict(kf, dt) == TEMSYS_OK);
        (void)obs_kalman_update(kf, y_med, 0.02f);
    }

    temsys_real_t x_est[2] = { 0 };
    assert(obs_kalman_get_state(kf, x_est) == TEMSYS_OK);
    assert((float)TEMSYS_FABS(x_est[0] - truth) < 0.25f);
    assert((float)TEMSYS_FABS(x_est[1] - (temsys_real_t)1.2) < 0.35f);
    printf("PASS  test_sil_median_and_kalman_against_outliers       \xe2\x94\x82 pos=%.3f vs %.3f, vel=%.3f\n",
           (double)x_est[0], (double)truth, (double)x_est[1]);
}

static void test_sil_ramp_pid_dtc_and_imc_so(void)
{
    const temsys_real_t dt = 0.02f;
    enum { DELAY = 10 };

    /* 1. Ramp + PID + DTC on delayed 1st-order plant with load disturbance. */
    sim_plant_storage_t p_mem;
    temsys_real_t p_delay_buf[DELAY];
    sim_plant_handle_t plant = NULL;
    sim_plant_config_t p_cfg = SIM_PLANT_DEFAULT_FOPDT(dt, 1.5f, 0.3f, DELAY, p_delay_buf);
    p_cfg.disturbance = -0.3f;
    p_cfg.disturbance_schedule.mode = SIM_SCHEDULE_ONCE;
    p_cfg.disturbance_schedule.start_s = 3.0f;
    p_cfg.disturbance_schedule.duration_s = 1.0f;
    assert(sim_plant_init(&p_mem, &p_cfg, &plant) == TEMSYS_OK);

    ctrl_ramp_storage_t r_mem;
    temsys_real_t r_buf[CTRL_RAMP_BUFFER_SIZE(1)];
    ctrl_ramp_handle_t ramp = NULL;
    const ctrl_ramp_config_t r_cfg = {
        .dim = 1u, .sample_period_s = dt, .max_rise_rate_per_s = 3.0f, .memory_buffer = r_buf
    };
    assert(ctrl_ramp_init(&r_mem, &r_cfg, &ramp) == TEMSYS_OK);

    ctrl_pid_storage_t pid_mem;
    temsys_real_t pid_buf[CTRL_PID_BUFFER_SIZE(1)];
    ctrl_pid_handle_t pid = NULL;
    ctrl_pid_config_t pid_cfg = CTRL_PID_CONFIG_DEFAULT(1u, dt, 1.5f, 4.0f, 0.0f, pid_buf);
    pid_cfg.out_min = -10.0f;
    pid_cfg.out_max = 10.0f;
    assert(ctrl_pid_init(&pid_mem, &pid_cfg, &pid) == TEMSYS_OK);

    ctrl_dtc_storage_t dtc_mem;
    temsys_real_t dtc_buf[CTRL_DTC_BUFFER_SIZE(DELAY)];
    ctrl_dtc_handle_t dtc = NULL;
    const ctrl_dtc_config_t dtc_cfg = {
        .model = CTRL_DTC_MODEL_FIRST_ORDER,
        .sample_period_s = dt,
        .plant_gain = 1.5f,
        .plant_time_constant_s = 0.3f,
        .delay_steps = DELAY,
        .mismatch_filter_tau_s = 0.05f,
        .delay_buffer = dtc_buf
    };
    assert(ctrl_dtc_init(&dtc_mem, &dtc_cfg, &dtc) == TEMSYS_OK);

    temsys_real_t y = 0.0f;
    for (size_t k = 0u; k < 300u; ++k) {
        temsys_real_t sp_ramped = 0.0f;
        temsys_real_t y_comp = 0.0f;
        temsys_real_t u = 0.0f;
        assert(ctrl_ramp_process_scalar(ramp, 3.0f, &sp_ramped) == TEMSYS_OK);
        assert(ctrl_dtc_compensate(dtc, y, &y_comp) == TEMSYS_OK);
        assert(ctrl_pid_process_scalar(pid, sp_ramped, y_comp, 0.0f, NULL, &u) == TEMSYS_OK);
        assert(ctrl_dtc_update_control(dtc, u) == TEMSYS_OK);
        assert(sim_plant_step(plant, u, &y) == TEMSYS_OK);
    }
    assert((float)TEMSYS_FABS(y - (temsys_real_t)3.0) < 0.08f);

    /* 2. IMC (SO) + DTC on delayed 2nd-order plant with slight gain mismatch. */
    sim_plant_storage_t p2_mem;
    temsys_real_t p2_delay_buf[8];
    sim_plant_handle_t plant2 = NULL;
    sim_plant_config_t p2_cfg = SIM_PLANT_DEFAULT_SOPDT(dt, 1.05f, 4.0f, 0.7f);
    p2_cfg.delay_samples = 8u;
    p2_cfg.delay_buffer = p2_delay_buf;
    assert(sim_plant_init(&p2_mem, &p2_cfg, &plant2) == TEMSYS_OK);

    ctrl_imc_storage_t imc_mem;
    temsys_real_t imc_buf[CTRL_IMC_BUFFER_SIZE(1)];
    ctrl_imc_handle_t imc = NULL;
    const ctrl_imc_config_t imc_cfg = {
        .dim = 1u, .order = CTRL_IMC_ORDER_SECOND, .sample_period_s = dt,
        .plant_gain = 1.0f, .plant_natural_freq_rad_s = 4.0f, .plant_damping_ratio = 0.7f,
        .control_time_constant_s = 0.25f, .out_min = -20.0f, .out_max = 20.0f, .memory_buffer = imc_buf
    };
    assert(ctrl_imc_init(&imc_mem, &imc_cfg, &imc) == TEMSYS_OK);

    ctrl_dtc_storage_t dtc2_mem;
    temsys_real_t dtc2_buf[CTRL_DTC_BUFFER_SIZE(8)];
    ctrl_dtc_handle_t dtc2 = NULL;
    const ctrl_dtc_config_t dtc2_cfg = {
        .model = CTRL_DTC_MODEL_SECOND_ORDER,
        .sample_period_s = dt,
        .plant_gain = 1.0f,
        .plant_natural_freq_rad_s = 4.0f,
        .plant_damping_ratio = 0.7f,
        .delay_steps = 8u,
        .mismatch_filter_tau_s = 0.1f,
        .delay_buffer = dtc2_buf
    };
    assert(ctrl_dtc_init(&dtc2_mem, &dtc2_cfg, &dtc2) == TEMSYS_OK);

    temsys_real_t y2 = 0.0f;
    for (size_t k = 0u; k < 300u; ++k) {
        temsys_real_t y_comp = 0.0f;
        temsys_real_t u = 0.0f;
        assert(ctrl_dtc_compensate(dtc2, y2, &y_comp) == TEMSYS_OK);
        assert(ctrl_imc_process_scalar(imc, 2.0f, y_comp, &u) == TEMSYS_OK);
        assert(ctrl_dtc_update_control(dtc2, u) == TEMSYS_OK);
        assert(sim_plant_step(plant2, u, &y2) == TEMSYS_OK);
    }
    assert((float)TEMSYS_FABS(y2 - (temsys_real_t)2.0) < 0.08f);

    /* 3. sig_spectral detecting a sine wave generated by sim_signal. */
    enum { FFT_N = 64 };
    const temsys_real_t fs = 320.0f;
    const sim_signal_config_t tone = SIM_SIGNAL_DEFAULT_SINE((temsys_real_t)1.0 / fs, 1.0f, 40.0f);
    temsys_real_t samples[FFT_N];
    temsys_real_t work[SIG_SPECTRAL_RFFT_BUFFER_SIZE(FFT_N)];
    temsys_real_t mag[FFT_N / 2 + 1];
    sig_spectral_goertzel_t goertzel;
    assert(sig_spectral_goertzel_init(&goertzel, 40.0f, fs, FFT_N) == TEMSYS_OK);

    bool g_ready = false;
    for (size_t k = 0u; k < FFT_N; ++k) {
        samples[k] = sim_signal_sample(&tone, k);
        assert(sig_spectral_goertzel_push(&goertzel, samples[k], &g_ready) == TEMSYS_OK);
    }
    assert(g_ready == true);
    temsys_real_t g_mag = 0.0f;
    assert(sig_spectral_goertzel_get_magnitude(&goertzel, &g_mag) == TEMSYS_OK);
    assert((float)TEMSYS_FABS(g_mag - (temsys_real_t)1.0) < 0.05f);

    sig_spectral_rfft_t rfft;
    assert(sig_spectral_rfft_init(&rfft, FFT_N, false, work) == TEMSYS_OK);
    assert(sig_spectral_rfft_compute(&rfft, samples, mag) == TEMSYS_OK);
    temsys_real_t peak_hz = 0.0f;
    assert(sig_spectral_rfft_peak_freq(mag, FFT_N, fs, NULL, &peak_hz, NULL) == TEMSYS_OK);
    assert((float)TEMSYS_FABS(peak_hz - (temsys_real_t)40.0) < 1e-3f);

    printf("PASS  test_sil_ramp_pid_dtc_and_imc_so                  \xe2\x94\x82 y_pid=%.3f, y_imc2=%.3f, peak=%.1f Hz\n",
           (double)y, (double)y2, (double)peak_hz);
}

static void test_sil_combined_fault_stress(void)
{
    const temsys_real_t dt = (temsys_real_t)0.02;
    sim_plant_storage_t p_st;
    sim_plant_handle_t plant = NULL;
    sim_plant_config_t p_cfg = SIM_PLANT_DEFAULT_FOPDT(dt, 1.0f, 0.5f, 0u, NULL);
    assert(sim_plant_init(&p_st, &p_cfg, &plant) == TEMSYS_OK);

    sim_sensor_storage_t s_st;
    sim_sensor_handle_t sensor = NULL;
    sim_sensor_config_t s_cfg = SIM_SENSOR_DEFAULT(dt, 42u);
    s_cfg.noise_std = (temsys_real_t)0.05;
    s_cfg.outlier_prob = (temsys_real_t)0.05;
    s_cfg.outlier_magnitude = (temsys_real_t)25.0;
    s_cfg.dropout_prob = (temsys_real_t)0.05;
    assert(sim_sensor_init(&s_st, &s_cfg, &sensor) == TEMSYS_OK);

    flt_median_storage_t m_st;
    temsys_real_t m_buf[FLT_MEDIAN_BUFFER_SIZE(1, 5)];
    flt_median_handle_t med = NULL;
    flt_median_config_t m_cfg = { .dim = 1u, .window_size = 5u, .memory_buffer = m_buf };
    assert(flt_median_init(&m_st, &m_cfg, &med) == TEMSYS_OK);

    obs_kalman_storage_t k_st;
    obs_kalman_handle_t kal = NULL;
    obs_kalman_config_t k_cfg = {
        .model = OBS_KALMAN_MODEL_CV,
        .process_noise = (temsys_real_t)0.2,
        .initial_cov = (temsys_real_t)1.0,
        .gate_sigma = (temsys_real_t)4.0
    };
    assert(obs_kalman_init(&k_st, &k_cfg, &kal) == TEMSYS_OK);

    ctrl_pid_storage_t c_st;
    temsys_real_t c_buf[CTRL_PID_BUFFER_SIZE(1)];
    ctrl_pid_handle_t pid = NULL;
    ctrl_pid_config_t c_cfg = CTRL_PID_CONFIG_DEFAULT(1u, dt, 2.0f, 1.5f, 0.05f, c_buf);
    c_cfg.out_min = (temsys_real_t)-10.0;
    c_cfg.out_max = (temsys_real_t)10.0;
    c_cfg.meas_min = (temsys_real_t)-50.0;
    c_cfg.meas_max = (temsys_real_t)50.0;
    c_cfg.stale_sample_limit = 5u;
    c_cfg.stale_sample_epsilon = (temsys_real_t)1e-6;
    assert(ctrl_pid_init(&c_st, &c_cfg, &pid) == TEMSYS_OK);

    temsys_real_t y = (temsys_real_t)0.0;
    temsys_real_t u = (temsys_real_t)0.0;
    int nan_rejected = 0;

    for (int k = 0; k < 250; ++k) {
        assert(sim_plant_step(plant, u, &y) == TEMSYS_OK);
        temsys_real_t y_meas = (temsys_real_t)0.0;
        assert(sim_sensor_apply(sensor, y, &y_meas) == TEMSYS_OK);

        if (k == 100) {
            y_meas = (temsys_real_t)NAN;
            temsys_real_t tmp = (temsys_real_t)0.0;
            if (flt_median_process_scalar(med, y_meas, &tmp) == TEMSYS_ERR_NON_FINITE) {
                ++nan_rejected;
            }
            continue;
        }

        temsys_real_t y_med = (temsys_real_t)0.0;
        assert(flt_median_process_scalar(med, y_meas, &y_med) == TEMSYS_OK);
        assert(obs_kalman_predict(kal, dt) == TEMSYS_OK);
        temsys_status_t kst = obs_kalman_update(kal, y_med, (temsys_real_t)0.05);
        assert(kst == TEMSYS_OK || kst == TEMSYS_ERR_FAULT_ACTIVE);

        temsys_real_t state[2] = { 0 };
        assert(obs_kalman_get_state(kal, state) == TEMSYS_OK);
        assert(TEMSYS_ISFINITE(state[0]));

        temsys_status_t cst = ctrl_pid_process_scalar(pid, (temsys_real_t)5.0, state[0], (temsys_real_t)0.0, NULL, &u);
        assert(cst == TEMSYS_OK || cst == TEMSYS_ERR_FAULT_ACTIVE);
        assert(TEMSYS_ISFINITE(u));
        assert(u >= (temsys_real_t)-10.0 && u <= (temsys_real_t)10.0);
    }

#if TEMSYS_ENABLE_SAFETY_CHECKS
    assert(nan_rejected == 1);
#else
    (void)nan_rejected;
#endif
    assert(ctrl_pid_deinit(pid) == TEMSYS_OK);
    assert(obs_kalman_deinit(kal) == TEMSYS_OK);
    assert(flt_median_deinit(med) == TEMSYS_OK);
    printf("PASS  test_sil_combined_fault_stress                    \xe2\x94\x82 final_y=%.3f, final_u=%.3f\n", (double)y, (double)u);
}

#if TEMSYS_ENABLE_DYNAMIC_ALLOC
static void test_dynamic_create_destroy_parity(void)
{
    att_mahony_handle_t mah = NULL;
    att_mahony_config_t mah_cfg = { .sample_period_s = (temsys_real_t)0.01, .kp = (temsys_real_t)1.0 };
    assert(att_mahony_create(&mah_cfg, &mah) == TEMSYS_OK);
    assert(att_mahony_destroy(mah) == TEMSYS_OK);

    obs_kalman_handle_t kal = NULL;
    obs_kalman_config_t kal_cfg = {
        .model = OBS_KALMAN_MODEL_CV,
        .process_noise = (temsys_real_t)0.1,
        .history_len = 16u
    };
    assert(obs_kalman_create(&kal_cfg, &kal) == TEMSYS_OK);
    assert(obs_kalman_destroy(kal) == TEMSYS_OK);

    obs_ekf_handle_t ekf = NULL;
    obs_ekf_config_t ekf_cfg = {
        .dim = 2u,
        .predict_fn = NULL,
        .process_noise_std_scalar = (temsys_real_t)0.1
    };
    assert(obs_ekf_create(&ekf_cfg, &ekf) == TEMSYS_ERR_INVALID_ARG);

    ctrl_dtc_handle_t dtc = NULL;
    ctrl_dtc_config_t dtc_cfg = {
        .model = CTRL_DTC_MODEL_FIRST_ORDER,
        .sample_period_s = (temsys_real_t)0.1,
        .plant_gain = (temsys_real_t)1.0,
        .plant_time_constant_s = (temsys_real_t)1.0,
        .delay_steps = 4u
    };
    assert(ctrl_dtc_create(&dtc_cfg, &dtc) == TEMSYS_OK);
    assert(ctrl_dtc_destroy(dtc) == TEMSYS_OK);

    ctrl_leadlag_handle_t ll = NULL;
    ctrl_leadlag_config_t ll_cfg = { .dim = 1u, .sample_period_s = (temsys_real_t)0.01, .gain = (temsys_real_t)1.0 };
    assert(ctrl_leadlag_create(&ll_cfg, &ll) == TEMSYS_OK);
    assert(ctrl_leadlag_destroy(ll) == TEMSYS_OK);

    ctrl_onoff_handle_t oo = NULL;
    ctrl_onoff_config_t oo_cfg = { .dim = 1u, .sample_period_s = (temsys_real_t)0.1, .hysteresis = (temsys_real_t)1.0 };
    assert(ctrl_onoff_create(&oo_cfg, &oo) == TEMSYS_OK);
    assert(ctrl_onoff_destroy(oo) == TEMSYS_OK);

    ctrl_ramp_handle_t rm = NULL;
    ctrl_ramp_config_t rm_cfg = { .dim = 1u, .sample_period_s = (temsys_real_t)0.1, .max_rise_rate_per_s = (temsys_real_t)1.0 };
    assert(ctrl_ramp_create(&rm_cfg, &rm) == TEMSYS_OK);
    assert(ctrl_ramp_destroy(rm) == TEMSYS_OK);

    const flt_biquad_section_t sec = { .b0 = (temsys_real_t)1.0 };
    flt_biquad_handle_t bq = NULL;
    flt_biquad_config_t bq_cfg = { .dim = 1u, .num_sections = 1u, .sections = &sec };
    assert(flt_biquad_create(&bq_cfg, &bq) == TEMSYS_OK);
    assert(flt_biquad_destroy(bq) == TEMSYS_OK);

    flt_complementary_handle_t cp = NULL;
    flt_complementary_config_t cp_cfg = { .dim = 1u, .mode = FLT_COMPLEMENTARY_MODE_DIRECT, .alpha = (temsys_real_t)0.9 };
    assert(flt_complementary_create(&cp_cfg, &cp) == TEMSYS_OK);
    assert(flt_complementary_destroy(cp) == TEMSYS_OK);

    flt_diff_handle_t df = NULL;
    flt_diff_config_t df_cfg = { .dim = 1u, .sample_period_s = (temsys_real_t)0.01 };
    assert(flt_diff_create(&df_cfg, &df) == TEMSYS_OK);
    assert(flt_diff_destroy(df) == TEMSYS_OK);

    flt_median_handle_t md = NULL;
    flt_median_config_t md_cfg = { .dim = 1u, .window_size = 3u };
    assert(flt_median_create(&md_cfg, &md) == TEMSYS_OK);
    assert(flt_median_destroy(md) == TEMSYS_OK);

    flt_notch_handle_t nt = NULL;
    flt_notch_config_t nt_cfg = {
        .dim = 1u,
        .sample_rate_hz = (temsys_real_t)1000.0,
        .center_freq_hz = (temsys_real_t)60.0,
        .q_factor = (temsys_real_t)5.0
    };
    assert(flt_notch_create(&nt_cfg, &nt) == TEMSYS_OK);
    assert(flt_notch_destroy(nt) == TEMSYS_OK);

    ctrl_autotune_handle_t at = NULL;
    ctrl_autotune_config_t at_cfg = {
        .method = CTRL_AUTOTUNE_METHOD_RELAY,
        .rule = CTRL_AUTOTUNE_RULE_IMC_LAMBDA,
        .sample_period_s = (temsys_real_t)0.05,
        .setpoint = (temsys_real_t)10.0,
        .bias_output = (temsys_real_t)2.0,
        .output_step = (temsys_real_t)1.0,
        .timeout_s = (temsys_real_t)10.0
    };
    assert(ctrl_autotune_create(&at_cfg, &at) == TEMSYS_OK);
    assert(ctrl_autotune_destroy(at) == TEMSYS_OK);

    printf("PASS  test_dynamic_create_destroy_parity                \xe2\x94\x82 13/13 modules\n");
}
#endif

static temsys_status_t sil_ekf_predict(const temsys_real_t *x,
                                       const temsys_real_t *u,
                                       temsys_real_t dt_s,
                                       temsys_real_t *out_x_next,
                                       temsys_real_t *out_f,
                                       void *ctx)
{
    (void)u;
    (void)ctx;
    out_x_next[0] = x[0] + (x[1] * dt_s);
    out_x_next[1] = x[1];
    out_f[0] = (temsys_real_t)1.0;
    out_f[1] = dt_s;
    out_f[2] = (temsys_real_t)0.0;
    out_f[3] = (temsys_real_t)1.0;
    return TEMSYS_OK;
}

static temsys_status_t sil_ekf_range_meas(const temsys_real_t *x,
                                          temsys_real_t *out_h,
                                          temsys_real_t *out_h_row,
                                          void *ctx)
{
    const temsys_real_t d = *(const temsys_real_t *)ctx;
    const temsys_real_t r = TEMSYS_SQRT((x[0] * x[0]) + (d * d));
    *out_h = r;
    out_h_row[0] = x[0] / r;
    out_h_row[1] = (temsys_real_t)0.0;
    return TEMSYS_OK;
}

static void test_sil_obs_ekf_and_delayed_kalman(void)
{
    const temsys_real_t dt = (temsys_real_t)0.02;

    /* 1. Nonlinear slant-range tracking with obs_ekf under noise and outliers. */
    sim_sensor_storage_t s_ekf_st;
    sim_sensor_handle_t s_ekf = NULL;
    sim_sensor_config_t s_ekf_cfg = SIM_SENSOR_DEFAULT(dt, 314u);
    s_ekf_cfg.noise_std = (temsys_real_t)0.05;
    s_ekf_cfg.outlier_prob = (temsys_real_t)0.05;
    s_ekf_cfg.outlier_magnitude = (temsys_real_t)8.0;
    assert(sim_sensor_init(&s_ekf_st, &s_ekf_cfg, &s_ekf) == TEMSYS_OK);

    temsys_real_t d_offset = (temsys_real_t)5.0;
    obs_ekf_storage_t ekf_st;
    obs_ekf_handle_t ekf = NULL;
    obs_ekf_config_t ekf_cfg = {
        .dim = 2u,
        .predict_fn = sil_ekf_predict,
        .process_noise_std_scalar = (temsys_real_t)0.05,
        .initial_std_scalar = (temsys_real_t)2.0,
        .gate_sigma = (temsys_real_t)4.0
    };
    assert(obs_ekf_init(&ekf_st, &ekf_cfg, &ekf) == TEMSYS_OK);
    const temsys_real_t init_x[2] = { (temsys_real_t)2.0, (temsys_real_t)1.0 };
    assert(obs_ekf_set_state(ekf, init_x) == TEMSYS_OK);

    temsys_real_t x_true = (temsys_real_t)2.0;
    const temsys_real_t v_true = (temsys_real_t)2.0;
    for (size_t k = 0u; k < 200u; ++k) {
        x_true += v_true * dt;
        const temsys_real_t r_true = TEMSYS_SQRT((x_true * x_true) + (d_offset * d_offset));
        temsys_real_t r_meas = (temsys_real_t)0.0;
        assert(sim_sensor_apply(s_ekf, r_true, &r_meas) == TEMSYS_OK);
        assert(obs_ekf_predict(ekf, NULL, dt) == TEMSYS_OK);
        temsys_status_t st = obs_ekf_update_scalar(ekf, r_meas, (temsys_real_t)0.08, sil_ekf_range_meas, &d_offset);
        assert(st == TEMSYS_OK || st == TEMSYS_ERR_FAULT_ACTIVE);
    }

    temsys_real_t x_ekf[2] = { 0 };
    temsys_real_t p_ekf[4] = { 0 };
    assert(obs_ekf_get_state(ekf, x_ekf) == TEMSYS_OK);
    assert(obs_ekf_get_covariance(ekf, p_ekf) == TEMSYS_OK);
    assert(TEMSYS_FABS(x_ekf[0] - x_true) < (temsys_real_t)0.25);
    assert(TEMSYS_FABS(x_ekf[1] - v_true) < (temsys_real_t)0.25);
    assert(p_ekf[0] >= (temsys_real_t)0.0 && p_ekf[3] >= (temsys_real_t)0.0);
    assert(obs_ekf_deinit(ekf) == TEMSYS_OK);

#if TEMSYS_ENABLE_DYNAMIC_ALLOC
    obs_ekf_handle_t ekf_dyn = NULL;
    assert(obs_ekf_create(&ekf_cfg, &ekf_dyn) == TEMSYS_OK);
    assert(obs_ekf_destroy(ekf_dyn) == TEMSYS_OK);
#endif

    /* 2. Delayed obs_kalman vs uncompensated obs_kalman on a 4-sample bus-latency sim_sensor. */
    enum { BUS_LAT = 4 };
    sim_sensor_storage_t s_lat_st;
    temsys_real_t s_lat_buf[SIM_SENSOR_LATENCY_BUFFER_SIZE(BUS_LAT)];
    sim_sensor_handle_t s_lat = NULL;
    sim_sensor_config_t s_lat_cfg = SIM_SENSOR_DEFAULT(dt, 777u);
    s_lat_cfg.noise_std = (temsys_real_t)0.02;
    s_lat_cfg.latency_samples = BUS_LAT;
    s_lat_cfg.latency_buffer = s_lat_buf;
    assert(sim_sensor_init(&s_lat_st, &s_lat_cfg, &s_lat) == TEMSYS_OK);

    obs_kalman_storage_t kf_raw_st, kf_del_st;
    temsys_real_t kf_hist[OBS_KALMAN_HISTORY_BUFFER_SIZE(32)];
    obs_kalman_handle_t kf_raw = NULL, kf_del = NULL;
    const obs_kalman_config_t kf_raw_cfg = {
        .model = OBS_KALMAN_MODEL_CV,
        .process_noise = (temsys_real_t)0.1,
        .initial_cov = (temsys_real_t)5.0
    };
    const obs_kalman_config_t kf_del_cfg = {
        .model = OBS_KALMAN_MODEL_CV,
        .process_noise = (temsys_real_t)0.1,
        .initial_cov = (temsys_real_t)5.0,
        .history_len = 32u,
        .history_buffer = kf_hist
    };
    assert(obs_kalman_init(&kf_raw_st, &kf_raw_cfg, &kf_raw) == TEMSYS_OK);
    assert(obs_kalman_init(&kf_del_st, &kf_del_cfg, &kf_del) == TEMSYS_OK);

    const temsys_real_t delay_s = (temsys_real_t)BUS_LAT * dt;
    temsys_real_t pos_true = (temsys_real_t)0.0;
    const temsys_real_t vel_true = (temsys_real_t)3.0;
    for (size_t k = 0u; k < 150u; ++k) {
        pos_true = vel_true * ((temsys_real_t)(k + 1u) * dt);
        temsys_real_t z_lat = (temsys_real_t)0.0;
        assert(sim_sensor_apply(s_lat, pos_true, &z_lat) == TEMSYS_OK);

        assert(obs_kalman_predict(kf_raw, dt) == TEMSYS_OK);
        assert(obs_kalman_predict(kf_del, dt) == TEMSYS_OK);

        if (k >= BUS_LAT) {
            assert(obs_kalman_update(kf_raw, z_lat, (temsys_real_t)0.01) == TEMSYS_OK);
            assert(obs_kalman_update_delayed(kf_del, 0u, z_lat, (temsys_real_t)0.01, delay_s) == TEMSYS_OK);
        }
    }

    temsys_real_t x_raw[2] = { 0 }, x_del[2] = { 0 };
    assert(obs_kalman_get_state(kf_raw, x_raw) == TEMSYS_OK);
    assert(obs_kalman_get_state(kf_del, x_del) == TEMSYS_OK);
    const temsys_real_t err_raw = TEMSYS_FABS(x_raw[0] - pos_true);
    const temsys_real_t err_del = TEMSYS_FABS(x_del[0] - pos_true);
    assert(err_del < err_raw);
    assert(err_del < (temsys_real_t)0.08);

    assert(obs_kalman_deinit(kf_raw) == TEMSYS_OK);
    assert(obs_kalman_deinit(kf_del) == TEMSYS_OK);
    printf("PASS  test_sil_obs_ekf_and_delayed_kalman               \xe2\x94\x82 ekf_x=%.3f vs %.3f, err_del=%.4f < err_raw=%.4f\n",
           (double)x_ekf[0], (double)x_true, (double)err_del, (double)err_raw);
}

static void test_sensor_burst_dropout_and_latency(void)
{
    const temsys_real_t dt = (temsys_real_t)0.05;
    sim_sensor_storage_t st;
    sim_sensor_handle_t sensor = NULL;
    temsys_real_t lat_buf[SIM_SENSOR_LATENCY_BUFFER_SIZE(3)];
    sim_sensor_config_t cfg = SIM_SENSOR_DEFAULT(dt, 77u);
    cfg.latency_samples = 3u;
    cfg.latency_buffer = lat_buf;
    assert(sim_sensor_init(&st, &cfg, &sensor) == TEMSYS_OK);

    temsys_real_t y = (temsys_real_t)0.0;
    for (int k = 0; k < 6; ++k) {
        assert(sim_sensor_apply(sensor, (temsys_real_t)(k + 1), &y) == TEMSYS_OK);
        if (k < 3) {
            assert(TEMSYS_FABS(y - (temsys_real_t)1.0) < (temsys_real_t)1e-5);
        } else {
            assert(TEMSYS_FABS(y - (temsys_real_t)(k - 2)) < (temsys_real_t)1e-5);
        }
    }

    /* Verify burst dropouts hold identical output for multiple consecutive samples */
    sim_sensor_config_t burst_cfg = SIM_SENSOR_DEFAULT(dt, 99u);
    burst_cfg.dropout_prob = (temsys_real_t)0.15;
    burst_cfg.dropout_burst_min = 3u;
    burst_cfg.dropout_burst_max = 5u;
    assert(sim_sensor_init(&st, &burst_cfg, &sensor) == TEMSYS_OK);

    temsys_real_t prev = (temsys_real_t)-1.0;
    int max_run = 0;
    int cur_run = 0;
    for (int k = 0; k < 200; ++k) {
        assert(sim_sensor_apply(sensor, (temsys_real_t)k, &y) == TEMSYS_OK);
        if (k > 0 && TEMSYS_FABS(y - prev) < (temsys_real_t)1e-6) {
            cur_run++;
            if (cur_run > max_run) {
                max_run = cur_run;
            }
        } else {
            cur_run = 0;
        }
        prev = y;
    }
    assert(max_run >= 3);
    printf("PASS  test_sensor_burst_dropout_and_latency             \xe2\x94\x82 max_freeze_run=%d\n", max_run);
}

typedef struct {
    ctrl_pid_handle_t pid;
} pid_adapter_ctx_t;

static temsys_status_t pid_adapter_reset(void *ctx)
{
    return ctrl_pid_reset(((pid_adapter_ctx_t *)ctx)->pid);
}

static temsys_status_t pid_adapter_step(void *ctx,
                                        temsys_real_t sp,
                                        temsys_real_t y,
                                        temsys_real_t dt_s,
                                        temsys_real_t *out_u)
{
    (void)dt_s;
    return ctrl_pid_process_scalar(((pid_adapter_ctx_t *)ctx)->pid, sp, y, (temsys_real_t)0.0, NULL, out_u);
}

typedef struct {
    ctrl_imc_handle_t imc;
    ctrl_dtc_handle_t dtc;
} imc_dtc_adapter_ctx_t;

static temsys_status_t imc_dtc_adapter_reset(void *ctx)
{
    imc_dtc_adapter_ctx_t *a = (imc_dtc_adapter_ctx_t *)ctx;
    temsys_status_t st = ctrl_imc_reset(a->imc);
    return (st == TEMSYS_OK) ? ctrl_dtc_reset(a->dtc) : st;
}

static temsys_status_t imc_dtc_adapter_step(void *ctx,
                                            temsys_real_t sp,
                                            temsys_real_t y,
                                            temsys_real_t dt_s,
                                            temsys_real_t *out_u)
{
    (void)dt_s;
    imc_dtc_adapter_ctx_t *a = (imc_dtc_adapter_ctx_t *)ctx;
    temsys_real_t y_comp = y;
    temsys_status_t st = ctrl_dtc_compensate(a->dtc, y, &y_comp);
    if (st != TEMSYS_OK) {
        return st;
    }
    st = ctrl_imc_process_scalar(a->imc, sp, y_comp, out_u);
    if (st != TEMSYS_OK) {
        return st;
    }
    return ctrl_dtc_update_control(a->dtc, *out_u);
}

static temsys_status_t kalman_adapter_reset(void *ctx)
{
    return obs_kalman_reset((obs_kalman_handle_t)ctx);
}

static temsys_status_t kalman_adapter_predict(void *ctx, temsys_real_t dt_s)
{
    return obs_kalman_predict((obs_kalman_handle_t)ctx, dt_s);
}

static temsys_status_t kalman_adapter_update(void *ctx, temsys_real_t z, temsys_real_t var)
{
    return obs_kalman_update((obs_kalman_handle_t)ctx, z, var);
}

static temsys_status_t kalman_adapter_get_state(void *ctx, temsys_real_t *out_state, size_t max_dim)
{
    if (max_dim < 2u) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    return obs_kalman_get_state((obs_kalman_handle_t)ctx, out_state);
}

static void test_sil_commissioning_and_interchangeable_runner(void)
{
    const temsys_real_t dt = (temsys_real_t)0.02;

    /* 1. Unknown delayed plant: K = 1.6, tau = 0.6 s, delay = 6 samples */
    sim_plant_storage_t p_st;
    temsys_real_t p_delay[6];
    sim_plant_handle_t plant = NULL;
    sim_plant_config_t p_cfg = SIM_PLANT_DEFAULT_FOPDT(dt, 1.6f, 0.6f, 6u, p_delay);
    p_cfg.u_min = (temsys_real_t)-10.0;
    p_cfg.u_max = (temsys_real_t)10.0;
    assert(sim_plant_init(&p_st, &p_cfg, &plant) == TEMSYS_OK);

    /* 2. Commission plant with ctrl_autotune STEP_FOPDT under mild noise */
    sim_sensor_storage_t id_s_st;
    sim_sensor_handle_t id_sensor = NULL;
    sim_sensor_config_t id_s_cfg = SIM_SENSOR_DEFAULT(dt, 11u);
    id_s_cfg.noise_std = (temsys_real_t)0.005;
    assert(sim_sensor_init(&id_s_st, &id_s_cfg, &id_sensor) == TEMSYS_OK);

    ctrl_autotune_storage_t at_st;
    ctrl_autotune_handle_t tuner = NULL;
    ctrl_autotune_config_t at_cfg = {
        .method = CTRL_AUTOTUNE_METHOD_STEP_FOPDT,
        .rule = CTRL_AUTOTUNE_RULE_IMC_LAMBDA,
        .sample_period_s = dt,
        .bias_output = (temsys_real_t)0.0,
        .output_step = (temsys_real_t)2.0,
        .filter_tau_s = (temsys_real_t)0.04,
        .safe_output = (temsys_real_t)0.0,
        .timeout_s = (temsys_real_t)20.0,
        .settle_band_ratio = (temsys_real_t)0.01,
        .settle_hold_s = (temsys_real_t)0.4
    };
    assert(ctrl_autotune_init(&at_st, &at_cfg, &tuner) == TEMSYS_OK);
    assert(ctrl_autotune_start(tuner) == TEMSYS_OK);

    temsys_real_t y_clean = (temsys_real_t)0.0;
    temsys_real_t u = (temsys_real_t)0.0;
    ctrl_autotune_state_t at_state = CTRL_AUTOTUNE_STATE_IDLE;
    for (int k = 0; k < 1000 && at_state != CTRL_AUTOTUNE_STATE_DONE; ++k) {
        temsys_real_t y_meas = (temsys_real_t)0.0;
        assert(sim_sensor_apply(id_sensor, y_clean, &y_meas) == TEMSYS_OK);
        assert(ctrl_autotune_step(tuner, y_meas, &u, &at_state) == TEMSYS_OK);
        assert(sim_plant_step(plant, u, &y_clean) == TEMSYS_OK);
    }
    assert(at_state == CTRL_AUTOTUNE_STATE_DONE);

    ctrl_autotune_result_t res;
    assert(ctrl_autotune_get_result(tuner, &res) == TEMSYS_OK);
    assert(res.valid);
    assert(TEMSYS_FABS(res.plant_gain - (temsys_real_t)1.6) < (temsys_real_t)0.15);
    assert(ctrl_autotune_deinit(tuner) == TEMSYS_OK);

    /* 3. Compare auto-tuned PID vs auto-tuned IMC+DTC using sim_run_closed_loop under jitter + latency + bursts */
    sim_sensor_storage_t run_s_st;
    temsys_real_t s_lat[SIM_SENSOR_LATENCY_BUFFER_SIZE(2)];
    sim_sensor_handle_t run_sensor = NULL;
    sim_sensor_config_t run_s_cfg = SIM_SENSOR_DEFAULT(dt, 23u);
    run_s_cfg.noise_std = (temsys_real_t)0.02;
    run_s_cfg.dropout_prob = (temsys_real_t)0.02;
    run_s_cfg.dropout_burst_min = 2u;
    run_s_cfg.dropout_burst_max = 3u;
    run_s_cfg.latency_samples = 2u;
    run_s_cfg.latency_buffer = s_lat;
    assert(sim_sensor_init(&run_s_st, &run_s_cfg, &run_sensor) == TEMSYS_OK);

    obs_kalman_storage_t kf_st;
    obs_kalman_handle_t kf = NULL;
    obs_kalman_config_t kf_cfg = {
        .model = OBS_KALMAN_MODEL_CV,
        .process_noise = (temsys_real_t)1.0,
        .initial_cov = (temsys_real_t)1.0,
        .gate_sigma = (temsys_real_t)5.0
    };
    assert(obs_kalman_init(&kf_st, &kf_cfg, &kf) == TEMSYS_OK);
    const sim_estimator_if_t est_if = {
        .ctx = kf,
        .reset = kalman_adapter_reset,
        .predict = kalman_adapter_predict,
        .update = kalman_adapter_update,
        .get_state = kalman_adapter_get_state
    };

    ctrl_pid_storage_t pid_st;
    temsys_real_t pid_buf[CTRL_PID_BUFFER_SIZE(1)];
    ctrl_pid_handle_t pid = NULL;
    ctrl_pid_config_t pid_cfg = CTRL_PID_CONFIG_DEFAULT(1u, dt, res.kp, res.ki, res.kd, pid_buf);
    pid_cfg.out_min = (temsys_real_t)-10.0;
    pid_cfg.out_max = (temsys_real_t)10.0;
    assert(ctrl_pid_init(&pid_st, &pid_cfg, &pid) == TEMSYS_OK);
    pid_adapter_ctx_t pid_ctx = { .pid = pid };
    const sim_controller_if_t pid_if = {
        .ctx = &pid_ctx,
        .reset = pid_adapter_reset,
        .step = pid_adapter_step
    };

    ctrl_imc_storage_t imc_st;
    temsys_real_t imc_buf[CTRL_IMC_BUFFER_SIZE(1)];
    ctrl_imc_handle_t imc = NULL;
    ctrl_imc_config_t imc_cfg = CTRL_IMC_CONFIG_DEFAULT(1u, dt, res.plant_gain, res.plant_time_constant_s,
                                                        res.control_time_constant_s, imc_buf);
    imc_cfg.out_min = (temsys_real_t)-10.0;
    imc_cfg.out_max = (temsys_real_t)10.0;
    assert(ctrl_imc_init(&imc_st, &imc_cfg, &imc) == TEMSYS_OK);

    const size_t dtc_delay = (res.delay_steps <= 20u) ? res.delay_steps : 20u;
    ctrl_dtc_storage_t dtc_st;
    temsys_real_t dtc_buf[CTRL_DTC_BUFFER_SIZE(20)];
    ctrl_dtc_handle_t dtc = NULL;
    ctrl_dtc_config_t dtc_cfg = {
        .model = CTRL_DTC_MODEL_FIRST_ORDER,
        .sample_period_s = dt,
        .plant_gain = res.plant_gain,
        .plant_time_constant_s = res.plant_time_constant_s,
        .delay_steps = dtc_delay,
        .mismatch_filter_tau_s = (temsys_real_t)0.05,
        .delay_buffer = dtc_buf
    };
    assert(ctrl_dtc_init(&dtc_st, &dtc_cfg, &dtc) == TEMSYS_OK);
    imc_dtc_adapter_ctx_t imc_ctx = { .imc = imc, .dtc = dtc };
    const sim_controller_if_t imc_if = {
        .ctx = &imc_ctx,
        .reset = imc_dtc_adapter_reset,
        .step = imc_dtc_adapter_step
    };

    sim_metrics_storage_t m_st;
    sim_metrics_handle_t metrics = NULL;
    sim_metrics_config_t m_cfg = SIM_METRICS_DEFAULT(dt, 4.0f);
    assert(sim_metrics_init(&m_st, &m_cfg, &metrics) == TEMSYS_OK);

    const sim_signal_config_t ref_cfg = SIM_SIGNAL_DEFAULT_STEP(dt, 4.0f);
    const sim_loop_config_t loop_cfg = {
        .sample_period_s = dt,
        .num_steps = 300u,
        .dt_jitter_ratio = (temsys_real_t)0.1,
        .jitter_seed = 55u,
        .meas_var = (temsys_real_t)0.05,
        .csv_out = NULL
    };

    assert(sim_run_closed_loop(plant, run_sensor, &ref_cfg, &pid_if, &est_if, metrics, &loop_cfg) == TEMSYS_OK);
    sim_metrics_report_t pid_rep;
    assert(sim_metrics_get_report(metrics, &pid_rep) == TEMSYS_OK);
    assert(pid_rep.steady_state_error < (temsys_real_t)0.5);

    assert(sim_run_closed_loop(plant, run_sensor, &ref_cfg, &imc_if, &est_if, metrics, &loop_cfg) == TEMSYS_OK);
    sim_metrics_report_t imc_rep;
    assert(sim_metrics_get_report(metrics, &imc_rep) == TEMSYS_OK);
    assert(imc_rep.steady_state_error < (temsys_real_t)0.5);

    /* Verify JSON export */
    FILE *json_fp = tmpfile();
    assert(json_fp != NULL);
    assert(sim_metrics_write_json(json_fp, "imc_dtc", &imc_rep) == TEMSYS_OK);
    assert(ftell(json_fp) > 50L);
    fclose(json_fp);

    assert(ctrl_dtc_deinit(dtc) == TEMSYS_OK);
    assert(ctrl_imc_deinit(imc) == TEMSYS_OK);
    assert(ctrl_pid_deinit(pid) == TEMSYS_OK);
    assert(obs_kalman_deinit(kf) == TEMSYS_OK);
    printf("PASS  test_sil_commissioning_and_interchangeable_runner \xe2\x94\x82 PID_IAE=%.3f, IMC_DTC_IAE=%.3f\n",
           (double)pid_rep.iae, (double)imc_rep.iae);
}

int main(void)
{
    printf("sim\n\xe2\x94\x80\xe2\x94\x80\xe2\x94\x80\n");
    test_schedule_modes();
    test_signal_generator();
    test_plant_models_and_delay();
    test_sensor_noise_quantization_and_faults();
    test_sensor_burst_dropout_and_latency();
    test_sil_closed_loop_pid_and_imc();
    test_sil_flt_lpf_snr_gain();
    test_sim_rls_identification();
    test_sil_median_and_kalman_against_outliers();
    test_sil_ramp_pid_dtc_and_imc_so();
    test_sil_combined_fault_stress();
    test_sil_commissioning_and_interchangeable_runner();
    test_sil_obs_ekf_and_delayed_kalman();
#if TEMSYS_ENABLE_DYNAMIC_ALLOC
    test_dynamic_create_destroy_parity();
#endif
    return 0;
}
