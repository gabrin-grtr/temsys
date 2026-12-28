/**
 * @file test_ctrl_imc.c
 * @brief Unit tests for ctrl_imc.
 */

#include <stdio.h>
#include <assert.h>
#include <math.h>
#include "ctrl_imc.h"
#include "../src/ctrl_imc_priv.h"

static void test_invalid_arguments(void)
{
    ctrl_imc_storage_t storage;
    ctrl_imc_handle_t imc = NULL;
    temsys_real_t mem_buf[CTRL_IMC_BUFFER_SIZE(2)];
    ctrl_imc_config_t config = {
        .dim = 2,
        .sample_period_s = 0.01f,
        .plant_gain = 1.0f,
        .plant_time_constant_s = 0.5f,
        .control_time_constant_s = 0.2f,
        .out_min = -10.0f,
        .out_max = 10.0f,
        .memory_buffer = mem_buf
    };

    assert(ctrl_imc_init(NULL, &config, &imc) == TEMSYS_ERR_INVALID_ARG);
    assert(ctrl_imc_init(&storage, NULL, &imc) == TEMSYS_ERR_INVALID_ARG);
    assert(ctrl_imc_init(&storage, &config, NULL) == TEMSYS_ERR_INVALID_ARG);

    config.memory_buffer = NULL;
    assert(ctrl_imc_init(&storage, &config, &imc) == TEMSYS_ERR_INVALID_ARG);
    config.memory_buffer = mem_buf;

    config.dim = 0;
    assert(ctrl_imc_init(&storage, &config, &imc) == TEMSYS_ERR_INVALID_ARG);
    config.dim = 2;

    config.plant_gain = 0.0f;
    assert(ctrl_imc_init(&storage, &config, &imc) == TEMSYS_ERR_INVALID_ARG);
    config.plant_gain = 1.0f;

    config.plant_time_constant_s = -0.1f;
    assert(ctrl_imc_init(&storage, &config, &imc) == TEMSYS_ERR_INVALID_ARG);
    config.plant_time_constant_s = 0.5f;

    config.out_min = 10.0f;
    config.out_max = -10.0f;
    assert(ctrl_imc_init(&storage, &config, &imc) == TEMSYS_ERR_INVALID_ARG);

    printf("PASS  test_invalid_arguments\n");
}

static void test_multidimensional_2d_simulation(void)
{
    ctrl_imc_storage_t storage;
    ctrl_imc_handle_t imc = NULL;
    temsys_real_t mem_buf[CTRL_IMC_BUFFER_SIZE(2)];
    const temsys_real_t dt = 0.01f;
    const temsys_real_t kp = 2.0f;
    const temsys_real_t tau_p = 0.2f;
    const temsys_real_t tau_c = 0.1f;

    ctrl_imc_config_t config = {
        .dim = 2,
        .sample_period_s = dt,
        .plant_gain = kp,
        .plant_time_constant_s = tau_p,
        .control_time_constant_s = tau_c,
        .out_min = -50.0f,
        .out_max = 50.0f,
        .memory_buffer = mem_buf
    };

    assert(ctrl_imc_init(&storage, &config, &imc) == TEMSYS_OK);
    assert(imc != NULL);

    temsys_real_t y[2] = { 0.0f, 0.0f };
    temsys_real_t u[2] = { 0.0f, 0.0f };
    const temsys_real_t sp[2] = { 5.0f, 10.0f };

    for (int i = 0; i < 200; ++i) {
        assert(ctrl_imc_process(imc, sp, y, u) == TEMSYS_OK);
        y[0] += (dt / tau_p) * (kp * u[0] - y[0]);
        y[1] += (dt / tau_p) * (kp * u[1] - y[1]);
    }

    assert(fabsf((float)(y[0] - sp[0])) < 0.05f);
    assert(fabsf((float)(y[1] - sp[1])) < 0.05f);

    assert(ctrl_imc_deinit(imc) == TEMSYS_OK);
    printf("PASS  test_multidimensional_2d_simulation       \xe2\x94\x82 y0=%.3f, y1=%.3f\n", (double)y[0], (double)y[1]);
}

static void test_multidimensional_distinct_parameters(void)
{
    ctrl_imc_storage_t storage;
    ctrl_imc_handle_t imc = NULL;
    temsys_real_t mem_buf[CTRL_IMC_BUFFER_SIZE(2)];
    const temsys_real_t dt = 0.01f;

    const temsys_real_t kps[2]   = { 1.0f, 3.0f };
    const temsys_real_t taus[2]  = { 0.5f, 0.2f };
    const temsys_real_t taucs[2] = { 0.1f, 0.05f };

    ctrl_imc_config_t config = {
        .dim = 2,
        .sample_period_s = dt,
        .plant_gain_array = kps,
        .plant_time_constant_s_array = taus,
        .control_time_constant_s_array = taucs,
        .out_min = -100.0f,
        .out_max = 100.0f,
        .memory_buffer = mem_buf
    };

    assert(ctrl_imc_init(&storage, &config, &imc) == TEMSYS_OK);
    assert(imc != NULL);

    /* Tustin coefficients: k1 = dt/(2*tau_c*kp) + tau_p/(tau_c*kp), k2 = dt/(2*tau_c*kp) - tau_p/(tau_c*kp). */
    assert(fabsf((float)imc->k1[0] - 5.05f) < 1e-4f);
    assert(fabsf((float)imc->k2[0] - (-4.95f)) < 1e-4f);

    assert(fabsf((float)imc->k1[1] - 1.3666667f) < 1e-4f);
    assert(fabsf((float)imc->k2[1] - (-1.3000000f)) < 1e-4f);

    assert(ctrl_imc_deinit(imc) == TEMSYS_OK);
    printf("PASS  test_multidimensional_distinct_parameters\n");
}

static void test_safety_and_defaults(void)
{
    ctrl_imc_storage_t storage;
    ctrl_imc_handle_t imc = NULL;
    temsys_real_t mem_buf[CTRL_IMC_BUFFER_SIZE(1)];
    ctrl_imc_config_t config = CTRL_IMC_CONFIG_DEFAULT(1, 0.01f, 1.0f, 0.5f, 0.1f, mem_buf);

    assert(ctrl_imc_init(&storage, &config, &imc) == TEMSYS_OK);

    temsys_real_t u = 0.0f;
    assert(ctrl_imc_process_scalar(imc, 1.0f, 0.0f, &u) == TEMSYS_OK);
    assert(u > (temsys_real_t)0.0);

    assert(ctrl_imc_process_scalar(imc, 1.0f, (temsys_real_t)NAN, &u) == TEMSYS_ERR_NON_FINITE);
    assert(fabsf((float)u) < 1e-6f);

    temsys_fault_flags_t flags = TEMSYS_FAULT_NONE;
    assert(ctrl_imc_get_fault_flags(imc, &flags) == TEMSYS_OK);
    assert((flags & TEMSYS_FAULT_NON_FINITE_INPUT) != 0u);

    assert(ctrl_imc_set_safe_output(imc, -2.5f) == TEMSYS_OK);
    assert(ctrl_imc_enter_safe_state(imc) == TEMSYS_OK);
    assert(ctrl_imc_process_scalar(imc, 1.0f, 0.0f, &u) == TEMSYS_ERR_FAULT_ACTIVE);
    assert(fabsf((float)u - (-2.5f)) < 1e-6f);

    assert(ctrl_imc_deinit(imc) == TEMSYS_OK);
    printf("PASS  test_safety_and_defaults\n");
}

static void test_bumpless_tuning_and_faults(void)
{
    ctrl_imc_storage_t storage;
    ctrl_imc_handle_t imc = NULL;
    temsys_real_t mem_buf[CTRL_IMC_BUFFER_SIZE(1)];
    ctrl_imc_config_t config = {
        .dim = 1,
        .sample_period_s = 0.01f,
        .plant_gain = 1.0f,
        .plant_time_constant_s = 0.5f,
        .control_time_constant_s = 0.2f,
        .out_min = -20.0f,
        .out_max = 20.0f,
        .safe_output = 0.5f,
        .meas_min = -10.0f,
        .meas_max = 10.0f,
        .stale_sample_limit = 3u,
        .stale_sample_epsilon = 0.0f,
        .auto_safe_on_fault = true,
        .memory_buffer = mem_buf
    };

    assert(ctrl_imc_init(&storage, &config, &imc) == TEMSYS_OK);

    /* Hot-tuning tau_c recomputes gains. */
    temsys_real_t k1_before = 0.0f, k2_before = 0.0f;
    temsys_real_t k1_after = 0.0f, k2_after = 0.0f;
    assert(ctrl_imc_get_gains(imc, 0, &k1_before, &k2_before) == TEMSYS_OK);
    assert(ctrl_imc_set_control_time_constant(imc, 0.1f) == TEMSYS_OK);
    assert(ctrl_imc_get_gains(imc, 0, &k1_after, &k2_after) == TEMSYS_OK);
    assert(fabsf((float)(k1_after - (temsys_real_t)2.0 * k1_before)) < 1e-4f);
    assert(fabsf((float)(k2_after - (temsys_real_t)2.0 * k2_before)) < 1e-4f);

    /* Bumpless transfer: MANUAL -> track -> AUTO. */
    assert(ctrl_imc_set_mode(imc, CTRL_IMC_MODE_MANUAL) == TEMSYS_OK);
    const temsys_real_t u_man = 4.0f;
    const temsys_real_t sp = 3.0f;
    const temsys_real_t y = 3.0f;
    assert(ctrl_imc_track_output(imc, &u_man, &sp, &y) == TEMSYS_OK);

    temsys_real_t u = 0.0f;
    assert(ctrl_imc_process_scalar(imc, sp, y, &u) == TEMSYS_OK);
    assert(fabsf((float)(u - u_man)) < 1e-5f);

    assert(ctrl_imc_set_mode(imc, CTRL_IMC_MODE_AUTO) == TEMSYS_OK);
    assert(ctrl_imc_process_scalar(imc, sp, y, &u) == TEMSYS_OK);
    assert(fabsf((float)(u - u_man)) < 1e-5f);

    temsys_real_t last_err = 1.0f;
    assert(ctrl_imc_get_last_error(imc, 0, &last_err) == TEMSYS_OK);
    assert(fabsf((float)last_err) < 1e-5f);

    /* Stale sample triggers auto-safe state on the 3rd consecutive repeat after track_output. */
    assert(ctrl_imc_process_scalar(imc, sp, y, &u) == TEMSYS_OK);
    assert(ctrl_imc_process_scalar(imc, sp, y, &u) == TEMSYS_ERR_FAULT_ACTIVE);
    assert(fabsf((float)(u - (temsys_real_t)0.5)) < 1e-5f);

    temsys_fault_flags_t flags = TEMSYS_FAULT_NONE;
    assert(ctrl_imc_get_fault_flags(imc, &flags) == TEMSYS_OK);
    assert((flags & TEMSYS_FAULT_STALE_SAMPLE) != 0u);
    assert((flags & TEMSYS_FAULT_SAFE_STATE) != 0u);

    /* Clear and verify out-of-range detection. */
    assert(ctrl_imc_clear_safe_state(imc) == TEMSYS_OK);
    assert(ctrl_imc_clear_fault_flags(imc) == TEMSYS_OK);
    assert(ctrl_imc_process_scalar(imc, sp, 15.0f, &u) == TEMSYS_ERR_FAULT_ACTIVE);
    assert(ctrl_imc_get_fault_flags(imc, &flags) == TEMSYS_OK);
    assert((flags & TEMSYS_FAULT_OUT_OF_RANGE) != 0u);

    assert(ctrl_imc_deinit(imc) == TEMSYS_OK);
    printf("PASS  test_bumpless_tuning_and_faults\n");
}

static void test_second_order_closed_loop(void)
{
    ctrl_imc_storage_t storage;
    ctrl_imc_handle_t imc = NULL;
    temsys_real_t mem_buf[CTRL_IMC_BUFFER_SIZE(1)];
    const temsys_real_t dt = 0.01f;
    const temsys_real_t kp = 2.0f;
    const temsys_real_t wn = 5.0f;
    const temsys_real_t zeta = 0.7f;

    const ctrl_imc_config_t config = {
        .dim = 1u,
        .order = CTRL_IMC_ORDER_SECOND,
        .sample_period_s = dt,
        .plant_gain = kp,
        .plant_natural_freq_rad_s = wn,
        .plant_damping_ratio = zeta,
        .control_time_constant_s = 0.2f,
        .out_min = -50.0f,
        .out_max = 50.0f,
        .memory_buffer = mem_buf
    };
    assert(ctrl_imc_init(&storage, &config, &imc) == TEMSYS_OK);

    temsys_real_t y = 0.0f;
    temsys_real_t dy = 0.0f;
    temsys_real_t u = 0.0f;
    const temsys_real_t sp = 4.0f;

    for (int k = 0; k < 300; ++k) {
        assert(ctrl_imc_process_scalar(imc, sp, y, &u) == TEMSYS_OK);
        /* Euler/semi-implicit integration of Gp(s) = kp*wn^2 / (s^2 + 2*zeta*wn*s + wn^2). */
        const temsys_real_t ddy = (wn * wn * ((kp * u) - y)) - ((temsys_real_t)2.0 * zeta * wn * dy);
        dy += ddy * dt;
        y += dy * dt;
    }

    assert((float)TEMSYS_FABS(y - sp) < 0.05f);
    assert(ctrl_imc_deinit(imc) == TEMSYS_OK);
    printf("PASS  test_second_order_closed_loop             \xe2\x94\x82 y=%.3f\n", (double)y);
}

int main(void)
{
    printf("ctrl_imc\n\xe2\x94\x80\xe2\x94\x80\xe2\x94\x80\xe2\x94\x80\xe2\x94\x80\xe2\x94\x80\xe2\x94\x80\xe2\x94\x80\n");
    test_invalid_arguments();
    test_multidimensional_2d_simulation();
    test_multidimensional_distinct_parameters();
    test_safety_and_defaults();
    test_bumpless_tuning_and_faults();
    test_second_order_closed_loop();
    return 0;
}
