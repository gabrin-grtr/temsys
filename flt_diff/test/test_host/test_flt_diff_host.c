/**
 * @file test_flt_diff_host.c
 * @brief Host unit tests for flt_diff.
 */

#include <stdio.h>
#include <assert.h>
#include <math.h>
#include "flt_diff.h"

int main(void)
{
    flt_diff_storage_t storage;
    flt_diff_handle_t flt = NULL;
    temsys_real_t buf[FLT_DIFF_BUFFER_SIZE(1)];
    const flt_diff_config_t cfg = {
        .dim = 1u, .sample_period_s = 0.01f, .filter_tau_s = 0.05f, .memory_buffer = buf
    };
    assert(flt_diff_init(&storage, &cfg, &flt) == TEMSYS_OK);

    temsys_real_t d = 0.0f;
    for (int k = 0; k < 100; ++k) {
        const temsys_real_t x = (temsys_real_t)3.5 * ((temsys_real_t)k * (temsys_real_t)0.01);
        assert(flt_diff_process_scalar(flt, x, &d) == TEMSYS_OK);
    }
    assert((float)TEMSYS_FABS(d - (temsys_real_t)3.5) < 0.05f);
    assert(flt_diff_deinit(flt) == TEMSYS_OK);
    printf("[PASS] test_flt_diff_host (d=%.3f)\n", (double)d);
    return 0;
}
