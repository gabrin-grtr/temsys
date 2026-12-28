/**
 * @file test_flt_notch_mcu.c
 * @brief MCU unit tests for flt_notch (Unity).
 */

#include "unity.h"
#include "flt_notch.h"

TEST_CASE("flt_notch passes DC signal", "[dsp][notch]")
{
    flt_notch_storage_t storage;
    flt_notch_handle_t flt = NULL;
    temsys_real_t buf[FLT_NOTCH_BUFFER_SIZE(1)];
    flt_notch_config_t config = {
        .dim = 1u,
        .sample_rate_hz = (temsys_real_t)1000.0,
        .center_freq_hz = (temsys_real_t)60.0,
        .q_factor = (temsys_real_t)5.0,
        .memory_buffer = buf
    };

    TEST_ASSERT_EQUAL(TEMSYS_OK, flt_notch_init(&storage, &config, &flt));
    temsys_real_t out = (temsys_real_t)0.0;
    for (int i = 0; i < 64; ++i) {
        TEST_ASSERT_EQUAL(TEMSYS_OK, flt_notch_process_scalar(flt, (temsys_real_t)2.0, &out));
    }
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 2.0f, (float)out);
    TEST_ASSERT_EQUAL(TEMSYS_OK, flt_notch_deinit(flt));
}
