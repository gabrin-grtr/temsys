/**
 * @file test_flt_biquad_mcu.c
 * @brief MCU unit tests for flt_biquad (Unity).
 */

#include "unity.h"
#include "flt_biquad.h"

TEST_CASE("flt_biquad passthrough section", "[dsp][biquad]")
{
    flt_biquad_storage_t storage;
    flt_biquad_handle_t flt = NULL;
    temsys_real_t buf[FLT_BIQUAD_BUFFER_SIZE(1, 1)];
    const flt_biquad_section_t sec = {
        .b0 = (temsys_real_t)1.0,
        .b1 = (temsys_real_t)0.0,
        .b2 = (temsys_real_t)0.0,
        .a1 = (temsys_real_t)0.0,
        .a2 = (temsys_real_t)0.0
    };
    flt_biquad_config_t config = {
        .dim = 1u,
        .num_sections = 1u,
        .sections = &sec,
        .memory_buffer = buf
    };

    TEST_ASSERT_EQUAL(TEMSYS_OK, flt_biquad_init(&storage, &config, &flt));
    temsys_real_t out = (temsys_real_t)0.0;
    TEST_ASSERT_EQUAL(TEMSYS_OK, flt_biquad_process_scalar(flt, (temsys_real_t)4.5, &out));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 4.5f, (float)out);
    TEST_ASSERT_EQUAL(TEMSYS_OK, flt_biquad_deinit(flt));
}
