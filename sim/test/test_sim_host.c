/**
 * @file test_sim_host.c
 * @brief Unit tests for sim module and SIL closed-loop benchmarks.
 */

#include <stdio.h>
#include <assert.h>
#include <math.h>
#include "sim_signal.h"
#include "sim_plant.h"
#include "sim_sensor.h"
#include "sim_metrics.h"
#include "ctrl_pid.h"
#include "ctrl_imc.h"
#include "filter_lpf.h"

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

    printf("[PASS] test_schedule_modes\n");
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

    printf("[PASS] test_signal_generator\n");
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

    printf("[PASS] test_plant_models_and_delay\n");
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

    printf("[PASS] test_sensor_noise_quantization_and_faults\n");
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
    sensor_cfg.enable_non_finite = true;
    sensor_cfg.non_finite_schedule = (sim_schedule_t){ .mode = SIM_SCHEDULE_ONCE, .start_s = 1.495f, .duration_s = 0.01f };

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
        if (k == 150u) {
            assert(st == TEMSYS_ERR_NON_FINITE);
            assert(TEMSYS_FABS(u) < (temsys_real_t)1e-6);
        } else {
            assert(st == TEMSYS_OK);
        }

        assert(sim_plant_step(plant, u, &y_clean) == TEMSYS_OK);
        assert(sim_metrics_update(metrics, 4.0f, y_clean, y_meas, y_clean, u) == TEMSYS_OK);
    }

    sim_metrics_report_t report;
    assert(sim_metrics_get_report(metrics, &report) == TEMSYS_OK);
    assert(report.steady_state_error < (temsys_real_t)0.05);
    assert(report.overshoot_pct < (temsys_real_t)5.0);
    assert(report.iae > (temsys_real_t)0.0);

    printf("[PASS] test_sil_closed_loop_pid_and_imc (IAE=%.3f, SSE=%.4f, TV=%.3f)\n",
           (double)report.iae, (double)report.steady_state_error, (double)report.control_tv);
}

static void test_sil_filter_lpf_snr_gain(void)
{
    const temsys_real_t dt = 0.005f;
    const sim_signal_config_t sig = SIM_SIGNAL_DEFAULT_SINE(dt, 1.0f, 1.0f);

    sim_sensor_storage_t sensor_mem;
    sim_sensor_handle_t sensor = NULL;
    sim_sensor_config_t sensor_cfg = SIM_SENSOR_DEFAULT(dt, 123u);
    sensor_cfg.noise_std = 0.25f;

    filter_lpf_storage_t lpf_mem;
    temsys_real_t lpf_buf[FILTER_LPF_BUFFER_SIZE(1)];
    filter_lpf_handle_t lpf = NULL;
    filter_lpf_config_t lpf_cfg = FILTER_LPF_CONFIG_CUTOFF(1u, 5.0f, dt, lpf_buf);

    sim_metrics_storage_t metrics_mem;
    sim_metrics_handle_t metrics = NULL;
    sim_metrics_config_t metrics_cfg = SIM_METRICS_DEFAULT(dt, 0.0f);

    assert(sim_sensor_init(&sensor_mem, &sensor_cfg, &sensor) == TEMSYS_OK);
    assert(filter_lpf_init(&lpf_mem, &lpf_cfg, &lpf) == TEMSYS_OK);
    assert(sim_metrics_init(&metrics_mem, &metrics_cfg, &metrics) == TEMSYS_OK);

    for (size_t k = 0u; k < 400u; ++k) {
        const temsys_real_t y_clean = sim_signal_sample(&sig, k);
        temsys_real_t y_meas = 0.0f;
        temsys_real_t y_filt = 0.0f;

        assert(sim_sensor_apply(sensor, y_clean, &y_meas) == TEMSYS_OK);
        assert(filter_lpf_process_scalar(lpf, y_meas, &y_filt) == TEMSYS_OK);
        assert(sim_metrics_update(metrics, y_clean, y_clean, y_meas, y_filt, 0.0f) == TEMSYS_OK);
    }

    sim_metrics_report_t report;
    assert(sim_metrics_get_report(metrics, &report) == TEMSYS_OK);
    assert(report.snr_gain_db > (temsys_real_t)3.0);

    printf("[PASS] test_sil_filter_lpf_snr_gain (RMSE=%.4f, SNR_gain=%.2f dB)\n",
           (double)report.rmse, (double)report.snr_gain_db);
}

int main(void)
{
    printf("--- Running Host Tests for sim ---\n");
    test_schedule_modes();
    test_signal_generator();
    test_plant_models_and_delay();
    test_sensor_noise_quantization_and_faults();
    test_sil_closed_loop_pid_and_imc();
    test_sil_filter_lpf_snr_gain();
    printf("--- All sim host tests passed successfully! ---\n");
    return 0;
}
