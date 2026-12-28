/**
 * @file test_ctrl_leadlag_mcu.c
 * @brief MCU unit tests for ctrl_leadlag (Unity).
 */

#include "unity.h"
#include "ctrl_leadlag.h"

TEST_CASE("ctrl_leadlag initialization and step", "[ctrl][leadlag]")
{
    ctrl_leadlag_storage_t storage;
    ctrl_leadlag_handle_t ctrl = NULL;
    temsys_real_t buf[CTRL_LEADLAG_BUFFER_SIZE(1)];
    ctrl_leadlag_config_t config = {
        .dim = 1u,
        .sample_period_s = (temsys_real_t)0.01,
        .gain = (temsys_real_t)2.0,
        .tau_zero_s = (temsys_real_t)0.05,
        .tau_pole_s = (temsys_real_t)0.05,
        .out_min = (temsys_real_t)0.0,
        .out_max = (temsys_real_t)0.0,
        .memory_buffer = buf
    };

    TEST_ASSERT_EQUAL(TEMSYS_OK, ctrl_leadlag_init(&storage, &config, &ctrl));
    temsys_real_t out = (temsys_real_t)0.0;
    TEST_ASSERT_EQUAL(TEMSYS_OK, ctrl_leadlag_process_scalar(ctrl, (temsys_real_t)3.0, &out));
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 6.0f, (float)out);
    TEST_ASSERT_EQUAL(TEMSYS_OK, ctrl_leadlag_deinit(ctrl));
}
