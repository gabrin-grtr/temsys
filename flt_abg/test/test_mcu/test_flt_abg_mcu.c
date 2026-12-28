/**
 * @file test_flt_abg_mcu.c
 * @brief MCU unit tests for flt_abg (Unity).
 */

#include "unity.h"
#include "flt_abg.h"

TEST_CASE("flt_abg N-D initialization and process", "[dsp][abg]")
{
    flt_abg_storage_t storage;
    flt_abg_handle_t filter = NULL;
    temsys_real_t mem_buf[FLT_ABG_BUFFER_SIZE(2)];
    flt_abg_config_t config = FLT_ABG_CONFIG_DEFAULT(2, 0.01f, 0.5f, 0.2f, 0.05f, mem_buf);

    TEST_ASSERT_EQUAL(TEMSYS_OK, flt_abg_init(&storage, &config, &filter));

    temsys_real_t init_p[2] = { 10.0f, -5.0f };
    temsys_real_t init_v[2] = { 1.0f, 2.0f };
    temsys_real_t init_a[2] = { 0.1f, 0.2f };
    TEST_ASSERT_EQUAL(TEMSYS_OK, flt_abg_set_state(filter, init_p, init_v, init_a));

    temsys_real_t p[2], v[2], a[2];
    flt_abg_output_t out = {
        .position = p,
        .velocity = v,
        .acceleration = a
    };
    TEST_ASSERT_EQUAL(TEMSYS_OK, flt_abg_get_state(filter, &out));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 10.0f, p[0]);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, -5.0f, p[1]);

    TEST_ASSERT_EQUAL(TEMSYS_OK, flt_abg_reset(filter));
    TEST_ASSERT_EQUAL(TEMSYS_OK, flt_abg_get_state(filter, &out));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, p[0]);

    TEST_ASSERT_EQUAL(TEMSYS_OK, flt_abg_deinit(filter));
}
