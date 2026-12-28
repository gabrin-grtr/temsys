/**
 * @file test_ctrl_ramp_mcu.c
 * @brief MCU unit tests for ctrl_ramp (Unity).
 */

#include "unity.h"
#include "ctrl_ramp.h"

TEST_CASE("ctrl_ramp linear rate limit", "[ctrl][ramp]")
{
    ctrl_ramp_storage_t storage;
    ctrl_ramp_handle_t ramp = NULL;
    temsys_real_t buf[CTRL_RAMP_BUFFER_SIZE(1)];
    ctrl_ramp_config_t config = {
        .dim = 1u,
        .sample_period_s = (temsys_real_t)0.1,
        .max_rise_rate_per_s = (temsys_real_t)10.0,
        .max_fall_rate_per_s = (temsys_real_t)0.0,
        .max_accel_per_s2 = (temsys_real_t)0.0,
        .memory_buffer = buf
    };

    TEST_ASSERT_EQUAL(TEMSYS_OK, ctrl_ramp_init(&storage, &config, &ramp));
    temsys_real_t out = (temsys_real_t)0.0;
    TEST_ASSERT_EQUAL(TEMSYS_OK, ctrl_ramp_process_scalar(ramp, (temsys_real_t)5.0, &out));
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 1.0f, (float)out);
    TEST_ASSERT_EQUAL(TEMSYS_OK, ctrl_ramp_deinit(ramp));
}
