/**
 * @file test_flt_lpf_mcu.c
 * @brief MCU unit tests for flt_lpf (Unity).
 */

#include "unity.h"
#include "flt_lpf.h"

TEST_CASE("flt_lpf N-D initialization and process", "[dsp][lpf]")
{
    flt_lpf_storage_t storage;
    flt_lpf_handle_t filter = NULL;
    temsys_real_t mem_buf[FLT_LPF_BUFFER_SIZE(3)];
    flt_lpf_config_t config = FLT_LPF_CONFIG_DEFAULT(3, 0.25f, mem_buf);

    TEST_ASSERT_EQUAL(TEMSYS_OK, flt_lpf_init(&storage, &config, &filter));

    temsys_real_t in[3] = { 10.0f, 20.0f, 30.0f };
    temsys_real_t out[3] = { 0 };
    TEST_ASSERT_EQUAL(TEMSYS_OK, flt_lpf_process(filter, in, out));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 2.5f, out[0]);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 5.0f, out[1]);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 7.5f, out[2]);

    TEST_ASSERT_EQUAL(TEMSYS_OK, flt_lpf_reset(filter));
    TEST_ASSERT_EQUAL(TEMSYS_OK, flt_lpf_get_output(filter, out));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, out[0]);

    TEST_ASSERT_EQUAL(TEMSYS_OK, flt_lpf_deinit(filter));
}
