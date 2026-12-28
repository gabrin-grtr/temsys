/**
 * @file test_flt_median_mcu.c
 * @brief MCU unit tests for flt_median (Unity).
 */

#include "unity.h"
#include "flt_median.h"

TEST_CASE("flt_median rejects single impulse outlier", "[dsp][median]")
{
    flt_median_storage_t storage;
    flt_median_handle_t flt = NULL;
    temsys_real_t buf[FLT_MEDIAN_BUFFER_SIZE(1, 3)];
    flt_median_config_t config = {
        .dim = 1u,
        .window_size = 3u,
        .memory_buffer = buf
    };

    TEST_ASSERT_EQUAL(TEMSYS_OK, flt_median_init(&storage, &config, &flt));
    temsys_real_t out = (temsys_real_t)0.0;
    TEST_ASSERT_EQUAL(TEMSYS_OK, flt_median_process_scalar(flt, (temsys_real_t)5.0, &out));
    TEST_ASSERT_EQUAL(TEMSYS_OK, flt_median_process_scalar(flt, (temsys_real_t)100.0, &out));
    TEST_ASSERT_EQUAL(TEMSYS_OK, flt_median_process_scalar(flt, (temsys_real_t)5.0, &out));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 5.0f, (float)out);
    TEST_ASSERT_EQUAL(TEMSYS_OK, flt_median_deinit(flt));
}
