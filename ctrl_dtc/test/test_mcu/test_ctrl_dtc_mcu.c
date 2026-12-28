/**
 * @file test_ctrl_dtc_mcu.c
 * @brief MCU unit tests for ctrl_dtc (Unity).
 */

#include "unity.h"
#include "ctrl_dtc.h"

TEST_CASE("ctrl_dtc first-order compensation step", "[ctrl][dtc]")
{
    ctrl_dtc_storage_t storage;
    ctrl_dtc_handle_t dtc = NULL;
    temsys_real_t buf[CTRL_DTC_BUFFER_SIZE(4)];
    ctrl_dtc_config_t config = {
        .model = CTRL_DTC_MODEL_FIRST_ORDER,
        .sample_period_s = (temsys_real_t)0.1,
        .plant_gain = (temsys_real_t)1.0,
        .plant_time_constant_s = (temsys_real_t)1.0,
        .delay_steps = 4u,
        .mismatch_filter_tau_s = (temsys_real_t)0.0,
        .delay_buffer = buf
    };

    TEST_ASSERT_EQUAL(TEMSYS_OK, ctrl_dtc_init(&storage, &config, &dtc));
    temsys_real_t y_comp = (temsys_real_t)0.0;
    TEST_ASSERT_EQUAL(TEMSYS_OK, ctrl_dtc_compensate(dtc, (temsys_real_t)0.0, &y_comp));
    TEST_ASSERT_EQUAL(TEMSYS_OK, ctrl_dtc_update_control(dtc, (temsys_real_t)1.0));
    TEST_ASSERT_EQUAL(TEMSYS_OK, ctrl_dtc_deinit(dtc));
}
