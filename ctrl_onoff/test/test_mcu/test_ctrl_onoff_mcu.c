/**
 * @file test_ctrl_onoff_mcu.c
 * @brief MCU unit tests for ctrl_onoff (Unity).
 */

#include "unity.h"
#include "ctrl_onoff.h"

TEST_CASE("ctrl_onoff hysteresis activation", "[ctrl][onoff]")
{
    ctrl_onoff_storage_t storage;
    ctrl_onoff_handle_t ctrl = NULL;
    temsys_real_t buf[CTRL_ONOFF_BUFFER_SIZE(1)];
    ctrl_onoff_config_t config = {
        .dim = 1u,
        .sample_period_s = (temsys_real_t)0.1,
        .hysteresis = (temsys_real_t)2.0,
        .on_output = (temsys_real_t)1.0,
        .off_output = (temsys_real_t)0.0,
        .safe_output = (temsys_real_t)0.0,
        .min_on_time_s = (temsys_real_t)0.0,
        .min_off_time_s = (temsys_real_t)0.0,
        .memory_buffer = buf
    };

    TEST_ASSERT_EQUAL(TEMSYS_OK, ctrl_onoff_init(&storage, &config, &ctrl));
    temsys_real_t u = (temsys_real_t)0.0;
    TEST_ASSERT_EQUAL(TEMSYS_OK, ctrl_onoff_process_scalar(ctrl, (temsys_real_t)20.0, (temsys_real_t)18.0, &u));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 1.0f, (float)u);
    TEST_ASSERT_EQUAL(TEMSYS_OK, ctrl_onoff_deinit(ctrl));
}
