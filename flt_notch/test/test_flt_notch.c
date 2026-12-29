/**
 * @file test_flt_notch.c
 * @brief Unit tests for flt_notch.
 */

#include <stdio.h>
#include <assert.h>
#include <math.h>
#include "flt_notch.h"

int main(void)
{
    flt_notch_storage_t storage;
    flt_notch_handle_t flt = NULL;
    temsys_real_t buf[FLT_NOTCH_BUFFER_SIZE(1)];
    const temsys_real_t fs = 1000.0f;
    const flt_notch_config_t cfg = {
        .dim = 1u, .sample_rate_hz = fs, .center_freq_hz = 60.0f, .q_factor = 10.0f, .memory_buffer = buf
    };
    assert(flt_notch_init(&storage, &cfg, &flt) == TEMSYS_OK);

    temsys_real_t max_notch_out = 0.0f;
    for (int k = 0; k < 500; ++k) {
        const temsys_real_t x = TEMSYS_SIN(TEMSYS_TWO_PI * (temsys_real_t)60.0 * ((temsys_real_t)k / fs));
        temsys_real_t y = 0.0f;
        assert(flt_notch_process_scalar(flt, x, &y) == TEMSYS_OK);
        if (k >= 350 && TEMSYS_FABS(y) > max_notch_out) {
            max_notch_out = TEMSYS_FABS(y);
        }
    }
    assert((float)max_notch_out < 0.05f);

    /* DC passes through unchanged. */
    assert(flt_notch_reset(flt) == TEMSYS_OK);
    temsys_real_t y_dc = 0.0f;
    for (int k = 0; k < 300; ++k) {
        assert(flt_notch_process_scalar(flt, 2.5f, &y_dc) == TEMSYS_OK);
    }
    assert((float)TEMSYS_FABS(y_dc - (temsys_real_t)2.5) < 1e-2f);

    /* Narrow Q=10 notch passes nearby 75 Hz tone cleanly. */
    assert(flt_notch_reset(flt) == TEMSYS_OK);
    temsys_real_t max_pass_out = (temsys_real_t)0.0;
    for (int k = 0; k < 500; ++k) {
        const temsys_real_t x = TEMSYS_SIN(TEMSYS_TWO_PI * (temsys_real_t)75.0 * ((temsys_real_t)k / fs));
        temsys_real_t y = (temsys_real_t)0.0;
        assert(flt_notch_process_scalar(flt, x, &y) == TEMSYS_OK);
        if (k >= 350 && TEMSYS_FABS(y) > max_pass_out) {
            max_pass_out = TEMSYS_FABS(y);
        }
    }
    assert((float)max_pass_out > 0.90f);
    assert(flt_notch_deinit(flt) == TEMSYS_OK);
    printf("PASS  test_flt_notch \xe2\x94\x82 60 Hz residual=%.4f\n", (double)max_notch_out);
    return 0;
}
