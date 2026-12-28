/**
 * @file test_flt_diff_mcu.c
 * @brief MCU unit tests for flt_diff (Unity).
 */

#include "unity.h"
#include "flt_diff.h"

TEST_CASE("flt_diff raw finite difference", "[dsp][diff]")
{
    flt_diff_storage_t storage;
    flt_diff_handle_t flt = NULL;
    temsys_real_t buf[FLT_DIFF_BUFFER_SIZE(1)];
    flt_diff_config_t config = {
        .dim = 1u,
        .sample_period_s = (temsys_real_t)0.1,
        .filter_tau_s = (temsys_real_t)0.0,
        .memory_buffer = buf
    };

    TEST_ASSERT_EQUAL(TEMSYS_OK, flt_diff_init(&storage, &config, &flt));
    temsys_real_t d = (temsys_real_t)0.0;
    TEST_ASSERT_EQUAL(TEMSYS_OK, flt_diff_process_scalar(flt, (temsys_real_t)1.0, &d));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, (float)d);
    TEST_ASSERT_EQUAL(TEMSYS_OK, flt_diff_process_scalar(flt, (temsys_real_t)2.0, &d));
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 10.0f, (float)d);
    TEST_ASSERT_EQUAL(TEMSYS_OK, flt_diff_deinit(flt));
}
