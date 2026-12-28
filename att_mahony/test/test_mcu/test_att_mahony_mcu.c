/**
 * @file test_att_mahony_mcu.c
 * @brief MCU unit tests for att_mahony (Unity).
 */

#include "unity.h"
#include "att_mahony.h"

TEST_CASE("att_mahony initialization and 6-DOF update", "[att][mahony]")
{
    att_mahony_storage_t storage;
    att_mahony_handle_t ahrs = NULL;
    att_mahony_config_t config = {
        .sample_period_s = (temsys_real_t)0.01,
        .kp = (temsys_real_t)1.0,
        .ki = (temsys_real_t)0.0
    };

    TEST_ASSERT_EQUAL(TEMSYS_OK, att_mahony_init(&storage, &config, &ahrs));
    TEST_ASSERT_EQUAL(TEMSYS_OK, att_mahony_update_6dof(ahrs,
                                                        (temsys_real_t)0.0, (temsys_real_t)0.0, (temsys_real_t)0.0,
                                                        (temsys_real_t)0.0, (temsys_real_t)0.0, (temsys_real_t)1.0));

    att_quat_t q = { 0 };
    TEST_ASSERT_EQUAL(TEMSYS_OK, att_mahony_get_quaternion(ahrs, &q));
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 1.0f, (float)q.q0);
    TEST_ASSERT_EQUAL(TEMSYS_OK, att_mahony_deinit(ahrs));
}
