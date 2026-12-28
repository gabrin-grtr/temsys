/**
 * @file test_ctrl_autotune.c
 * @brief Unit tests for ctrl_autotune.
 */

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "ctrl_autotune.h"

static void test_relay_autotune_fopdt(void)
{
    const temsys_real_t dt = (temsys_real_t)0.02;
    ctrl_autotune_storage_t storage;
    ctrl_autotune_handle_t tuner = NULL;
    ctrl_autotune_config_t cfg = {
        .method = CTRL_AUTOTUNE_METHOD_RELAY,
        .rule = CTRL_AUTOTUNE_RULE_TYREUS_LUYBEN,
        .sample_period_s = dt,
        .setpoint = (temsys_real_t)10.0,
        .bias_output = (temsys_real_t)5.0,
        .output_step = (temsys_real_t)2.0,
        .hysteresis = (temsys_real_t)0.2,
        .filter_tau_s = (temsys_real_t)0.02,
        .safe_output = (temsys_real_t)0.0,
        .timeout_s = (temsys_real_t)40.0,
        .min_cycles = 4u
    };

    assert(ctrl_autotune_init(&storage, &cfg, &tuner) == TEMSYS_OK);
    assert(ctrl_autotune_start(tuner) == TEMSYS_OK);

    /* Simulate FOPDT plant: K = 2.0, tau = 0.5 s, delay = 8 samples (0.16 s) */
    temsys_real_t delay_line[8];
    for (size_t i = 0u; i < 8u; ++i) {
        delay_line[i] = (temsys_real_t)5.0;
    }
    size_t head = 0u;
    temsys_real_t y = (temsys_real_t)10.0;
    const temsys_real_t a = TEMSYS_EXP(-dt / (temsys_real_t)0.5);
    const temsys_real_t b = (temsys_real_t)2.0 * ((temsys_real_t)1.0 - a);

    ctrl_autotune_state_t st = CTRL_AUTOTUNE_STATE_IDLE;
    temsys_real_t u = (temsys_real_t)5.0;
    for (int k = 0; k < 2000 && st != CTRL_AUTOTUNE_STATE_DONE; ++k) {
        assert(ctrl_autotune_step(tuner, y, &u, &st) == TEMSYS_OK);
        const temsys_real_t u_del = delay_line[head];
        delay_line[head] = u;
        head = (head + 1u) % 8u;
        y = (a * y) + (b * u_del);
    }

    assert(st == CTRL_AUTOTUNE_STATE_DONE);
    ctrl_autotune_result_t res;
    assert(ctrl_autotune_get_result(tuner, &res) == TEMSYS_OK);
    assert(res.valid);
    assert(res.ultimate_gain_ku > (temsys_real_t)0.5);
    assert(res.ultimate_period_tu_s > (temsys_real_t)0.3 && res.ultimate_period_tu_s < (temsys_real_t)3.0);
    assert(res.asymmetry_ratio > (temsys_real_t)0.7 && res.asymmetry_ratio < (temsys_real_t)1.4);
    assert(res.kp > (temsys_real_t)0.0 && res.ki > (temsys_real_t)0.0 && res.kd > (temsys_real_t)0.0);
    assert(ctrl_autotune_deinit(tuner) == TEMSYS_OK);

    printf("PASS  test_relay_autotune_fopdt       \xe2\x94\x82 Ku=%.3f, Tu=%.3f s, kp=%.3f, ki=%.3f, kd=%.4f\n",
           (double)res.ultimate_gain_ku, (double)res.ultimate_period_tu_s,
           (double)res.kp, (double)res.ki, (double)res.kd);
}

static void test_step_fopdt_identification(void)
{
    const temsys_real_t dt = (temsys_real_t)0.02;
    ctrl_autotune_storage_t storage;
    ctrl_autotune_handle_t tuner = NULL;
    ctrl_autotune_config_t cfg = {
        .method = CTRL_AUTOTUNE_METHOD_STEP_FOPDT,
        .rule = CTRL_AUTOTUNE_RULE_IMC_LAMBDA,
        .sample_period_s = dt,
        .bias_output = (temsys_real_t)1.0,
        .output_step = (temsys_real_t)2.0,
        .filter_tau_s = (temsys_real_t)0.0,
        .safe_output = (temsys_real_t)0.0,
        .timeout_s = (temsys_real_t)20.0,
        .settle_band_ratio = (temsys_real_t)0.005,
        .settle_hold_s = (temsys_real_t)0.4
    };

    assert(ctrl_autotune_init(&storage, &cfg, &tuner) == TEMSYS_OK);
    assert(ctrl_autotune_start(tuner) == TEMSYS_OK);

    /* True FOPDT: K = 1.5, tau = 0.8 s, delay = 10 samples (0.20 s) */
    temsys_real_t delay_line[10];
    for (size_t i = 0u; i < 10u; ++i) {
        delay_line[i] = (temsys_real_t)1.0;
    }
    size_t head = 0u;
    temsys_real_t y = (temsys_real_t)1.5;
    const temsys_real_t a = TEMSYS_EXP(-dt / (temsys_real_t)0.8);
    const temsys_real_t b = (temsys_real_t)1.5 * ((temsys_real_t)1.0 - a);

    ctrl_autotune_state_t st = CTRL_AUTOTUNE_STATE_IDLE;
    temsys_real_t u = (temsys_real_t)1.0;
    for (int k = 0; k < 1000 && st != CTRL_AUTOTUNE_STATE_DONE; ++k) {
        assert(ctrl_autotune_step(tuner, y, &u, &st) == TEMSYS_OK);
        const temsys_real_t u_del = delay_line[head];
        delay_line[head] = u;
        head = (head + 1u) % 10u;
        y = (a * y) + (b * u_del);
    }

    assert(st == CTRL_AUTOTUNE_STATE_DONE);
    ctrl_autotune_result_t res;
    assert(ctrl_autotune_get_result(tuner, &res) == TEMSYS_OK);
    assert(res.valid);
    assert(TEMSYS_FABS(res.plant_gain - (temsys_real_t)1.5) < (temsys_real_t)0.1);
    assert(TEMSYS_FABS(res.plant_time_constant_s - (temsys_real_t)0.8) < (temsys_real_t)0.15);
    assert(TEMSYS_FABS(res.dead_time_s - (temsys_real_t)0.2) < (temsys_real_t)0.1);
    assert(res.delay_steps >= 6u && res.delay_steps <= 14u);
    assert(res.kp > (temsys_real_t)0.0 && res.ki > (temsys_real_t)0.0);
    assert(ctrl_autotune_deinit(tuner) == TEMSYS_OK);

    printf("PASS  test_step_fopdt_identification  \xe2\x94\x82 K=%.3f, tau=%.3f s, theta=%.3f s, d=%zu\n",
           (double)res.plant_gain, (double)res.plant_time_constant_s,
           (double)res.dead_time_s, res.delay_steps);
}

static void test_safety_timeout_and_dynamic(void)
{
    ctrl_autotune_storage_t storage;
    ctrl_autotune_handle_t tuner = NULL;
    ctrl_autotune_config_t cfg = {
        .method = CTRL_AUTOTUNE_METHOD_RELAY,
        .rule = CTRL_AUTOTUNE_RULE_ZN_PI,
        .sample_period_s = (temsys_real_t)0.1,
        .setpoint = (temsys_real_t)10.0,
        .bias_output = (temsys_real_t)2.0,
        .output_step = (temsys_real_t)1.0,
        .safe_output = (temsys_real_t)-1.0,
        .meas_min = (temsys_real_t)0.0,
        .meas_max = (temsys_real_t)20.0,
        .timeout_s = (temsys_real_t)0.5
    };

    assert(ctrl_autotune_init(&storage, &cfg, &tuner) == TEMSYS_OK);
    assert(ctrl_autotune_start(tuner) == TEMSYS_OK);

    temsys_real_t u = (temsys_real_t)0.0;
    ctrl_autotune_state_t st = CTRL_AUTOTUNE_STATE_IDLE;
    for (int k = 0; k < 5; ++k) {
        assert(ctrl_autotune_step(tuner, (temsys_real_t)5.0, &u, &st) == TEMSYS_OK);
    }
    /* Next step hits timeout_s = 0.5 s */
    assert(ctrl_autotune_step(tuner, (temsys_real_t)5.0, &u, &st) == TEMSYS_ERR_FAULT_ACTIVE);
    assert(st == CTRL_AUTOTUNE_STATE_TIMEOUT);
    assert(TEMSYS_FABS(u - (temsys_real_t)(-1.0)) < (temsys_real_t)1e-5);

#if TEMSYS_ENABLE_SAFETY_CHECKS
    assert(ctrl_autotune_start(tuner) == TEMSYS_OK);
    assert(ctrl_autotune_step(tuner, (temsys_real_t)25.0, &u, &st) == TEMSYS_ERR_FAULT_ACTIVE);
    assert(st == CTRL_AUTOTUNE_STATE_ABORTED);
    temsys_fault_flags_t flags = TEMSYS_FAULT_NONE;
    assert(ctrl_autotune_get_fault_flags(tuner, &flags) == TEMSYS_OK);
    assert((flags & TEMSYS_FAULT_OUT_OF_RANGE) != 0u);

    assert(ctrl_autotune_start(tuner) == TEMSYS_OK);
    assert(ctrl_autotune_step(tuner, (temsys_real_t)NAN, &u, &st) == TEMSYS_ERR_NON_FINITE);
    assert(st == CTRL_AUTOTUNE_STATE_ABORTED);
#endif
    assert(ctrl_autotune_deinit(tuner) == TEMSYS_OK);

#if TEMSYS_ENABLE_DYNAMIC_ALLOC
    ctrl_autotune_handle_t dyn = NULL;
    assert(ctrl_autotune_create(&cfg, &dyn) == TEMSYS_OK);
    assert(ctrl_autotune_destroy(dyn) == TEMSYS_OK);
#endif
    printf("PASS  test_safety_timeout_and_dynamic\n");
}

int main(void)
{
    printf("ctrl_autotune\n\xe2\x94\x80\xe2\x94\x80\xe2\x94\x80\xe2\x94\x80\xe2\x94\x80\xe2\x94\x80\xe2\x94\x80\xe2\x94\x80\xe2\x94\x80\xe2\x94\x80\xe2\x94\x80\xe2\x94\x80\xe2\x94\x80\n");
    test_relay_autotune_fopdt();
    test_step_fopdt_identification();
    test_safety_timeout_and_dynamic();
    return 0;
}
