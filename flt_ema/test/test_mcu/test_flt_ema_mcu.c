/**
 * @file test_flt_ema_mcu.c
 * @brief MCU unit tests for flt_ema (Unity).
 */

#include "unity.h"
#include "flt_ema.h"

TEST_CASE("flt_ema N-D initialization and process", "[dsp][ema]")
{
    flt_ema_storage_t storage;
    flt_ema_handle_t filter = NULL;
    temsys_real_t mem_buf[FLT_EMA_BUFFER_SIZE(3)];
    flt_ema_config_t config = FLT_EMA_CONFIG_DEFAULT(3, 0.2f, mem_buf);

    TEST_ASSERT_EQUAL(TEMSYS_OK, flt_ema_init(&storage, &config, &filter));

    temsys_real_t in[3] = { 10.0f, 20.0f, 30.0f };
    temsys_real_t out[3] = { 0 };
    TEST_ASSERT_EQUAL(TEMSYS_OK, flt_ema_process(filter, in, out));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 2.0f, out[0]);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 4.0f, out[1]);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 6.0f, out[2]);

    TEST_ASSERT_EQUAL(TEMSYS_OK, flt_ema_reset(filter));
    TEST_ASSERT_EQUAL(TEMSYS_OK, flt_ema_get_average(filter, out));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, out[0]);

    TEST_ASSERT_EQUAL(TEMSYS_OK, flt_ema_deinit(filter));
}
