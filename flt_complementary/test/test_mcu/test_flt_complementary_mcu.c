/**
 * @file test_flt_complementary_mcu.c
 * @brief MCU unit tests for flt_complementary (Unity).
 */

#include "unity.h"
#include "flt_complementary.h"

TEST_CASE("flt_complementary direct blend", "[dsp][complementary]")
{
    flt_complementary_storage_t storage;
    flt_complementary_handle_t flt = NULL;
    temsys_real_t buf[FLT_COMPLEMENTARY_BUFFER_SIZE(1)];
    flt_complementary_config_t config = {
        .dim = 1u,
        .mode = FLT_COMPLEMENTARY_MODE_DIRECT,
        .sample_period_s = (temsys_real_t)0.01,
        .alpha = (temsys_real_t)0.8,
        .time_constant_s = (temsys_real_t)0.0,
        .memory_buffer = buf
    };

    TEST_ASSERT_EQUAL(TEMSYS_OK, flt_complementary_init(&storage, &config, &flt));
    temsys_real_t out = (temsys_real_t)0.0;
    TEST_ASSERT_EQUAL(TEMSYS_OK, flt_complementary_process_scalar(flt, (temsys_real_t)10.0, (temsys_real_t)0.0, &out));
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 2.0f, (float)out);
    TEST_ASSERT_EQUAL(TEMSYS_OK, flt_complementary_deinit(flt));
}
