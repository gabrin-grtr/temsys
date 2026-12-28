/**
 * @file test_ctrl_autotune_mcu.c
 * @brief MCU unit tests for ctrl_autotune (Unity).
 */

#include "unity.h"
#include "ctrl_autotune.h"

TEST_CASE("ctrl_autotune initialization and start", "[ctrl][autotune]")
{
    ctrl_autotune_storage_t storage;
    ctrl_autotune_handle_t tuner = NULL;
    ctrl_autotune_config_t cfg = {
        .method = CTRL_AUTOTUNE_METHOD_RELAY,
        .rule = CTRL_AUTOTUNE_RULE_IMC_LAMBDA,
        .sample_period_s = (temsys_real_t)0.05,
        .setpoint = (temsys_real_t)10.0,
        .bias_output = (temsys_real_t)2.0,
        .output_step = (temsys_real_t)1.0,
        .hysteresis = (temsys_real_t)0.2,
        .timeout_s = (temsys_real_t)10.0
    };

    TEST_ASSERT_EQUAL(TEMSYS_OK, ctrl_autotune_init(&storage, &cfg, &tuner));
    TEST_ASSERT_EQUAL(TEMSYS_OK, ctrl_autotune_start(tuner));
    temsys_real_t u = (temsys_real_t)0.0;
    ctrl_autotune_state_t st = CTRL_AUTOTUNE_STATE_IDLE;
    TEST_ASSERT_EQUAL(TEMSYS_OK, ctrl_autotune_step(tuner, (temsys_real_t)9.0, &u, &st));
    TEST_ASSERT_EQUAL(CTRL_AUTOTUNE_STATE_RUNNING, st);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 3.0f, (float)u);
    TEST_ASSERT_EQUAL(TEMSYS_OK, ctrl_autotune_deinit(tuner));
}
