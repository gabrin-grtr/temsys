/**
 * @file test_flt_biquad.c
 * @brief Unit tests for flt_biquad.
 */

#include <stdio.h>
#include <assert.h>
#include <math.h>
#include "flt_biquad.h"

int main(void)
{
    /* First-order reduction when b2 and a2 are zero. */
    flt_biquad_storage_t st_fo;
    flt_biquad_handle_t flt_fo = NULL;
    temsys_real_t buf_fo[FLT_BIQUAD_BUFFER_SIZE(1, 1)];
    const flt_biquad_section_t sec_fo[1] = {
        { .b0 = 0.2f, .b1 = 0.0f, .b2 = 0.0f, .a1 = -0.8f, .a2 = 0.0f }
    };
    const flt_biquad_config_t cfg_fo = {
        .dim = 1u, .num_sections = 1u, .sections = sec_fo, .memory_buffer = buf_fo
    };
    assert(flt_biquad_init(&st_fo, &cfg_fo, &flt_fo) == TEMSYS_OK);
    temsys_real_t y = 0.0f;
    for (int i = 0; i < 60; ++i) {
        assert(flt_biquad_process_scalar(flt_fo, 5.0f, &y) == TEMSYS_OK);
    }
    assert((float)TEMSYS_FABS(y - (temsys_real_t)5.0) < 1e-3f);
    assert(flt_biquad_deinit(flt_fo) == TEMSYS_OK);

    /* Two-section unity-gain low-pass response to DC input. */
    flt_biquad_storage_t st_sos;
    flt_biquad_handle_t flt_sos = NULL;
    temsys_real_t buf_sos[FLT_BIQUAD_BUFFER_SIZE(1, 2)];
    const flt_biquad_section_t secs[2] = {
        { .b0 = 0.067455f, .b1 = 0.134911f, .b2 = 0.067455f, .a1 = -1.142981f, .a2 = 0.412802f },
        { .b0 = 0.067455f, .b1 = 0.134911f, .b2 = 0.067455f, .a1 = -1.142981f, .a2 = 0.412802f }
    };
    const flt_biquad_config_t cfg_sos = {
        .dim = 1u, .num_sections = 2u, .sections = secs, .memory_buffer = buf_sos
    };
    assert(flt_biquad_init(&st_sos, &cfg_sos, &flt_sos) == TEMSYS_OK);
    for (int i = 0; i < 100; ++i) {
        assert(flt_biquad_process_scalar(flt_sos, 3.0f, &y) == TEMSYS_OK);
    }
    assert((float)TEMSYS_FABS(y - (temsys_real_t)3.0) < 1e-2f);
    assert(flt_biquad_process_scalar(flt_sos, (temsys_real_t)NAN, &y) == TEMSYS_ERR_NON_FINITE);
    assert(flt_biquad_deinit(flt_sos) == TEMSYS_OK);

    /* Unstable poles outside unit circle are rejected by Jury check. */
    const flt_biquad_section_t sec_bad[1] = {
        { .b0 = (temsys_real_t)1.0, .b1 = (temsys_real_t)0.0, .b2 = (temsys_real_t)0.0,
          .a1 = (temsys_real_t)0.0, .a2 = (temsys_real_t)1.5 }
    };
    const flt_biquad_config_t cfg_bad = {
        .dim = 1u, .num_sections = 1u, .sections = sec_bad, .memory_buffer = buf_fo
    };
    assert(flt_biquad_init(&st_fo, &cfg_bad, &flt_fo) == TEMSYS_ERR_INVALID_ARG);
    printf("PASS  test_flt_biquad\n");
    return 0;
}
