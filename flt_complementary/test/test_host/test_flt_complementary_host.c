/**
 * @file test_flt_complementary_host.c
 * @brief Host unit tests for flt_complementary.
 */

#include <stdio.h>
#include <assert.h>
#include <math.h>
#include "flt_complementary.h"

int main(void)
{
    flt_complementary_storage_t storage;
    flt_complementary_handle_t flt = NULL;
    temsys_real_t buf[FLT_COMPLEMENTARY_BUFFER_SIZE(1)];
    const flt_complementary_config_t cfg = {
        .dim = 1u,
        .mode = FLT_COMPLEMENTARY_MODE_INTEGRATE,
        .sample_period_s = 0.01f,
        .time_constant_s = 0.5f,
        .memory_buffer = buf
    };
    assert(flt_complementary_init(&storage, &cfg, &flt) == TEMSYS_OK);

    /* Ramp true value at 2.0/s; fast source is rate=2.0, slow source is true value. */
    temsys_real_t y = 0.0f;
    for (int k = 0; k <= 100; ++k) {
        const temsys_real_t truth = (temsys_real_t)2.0 * ((temsys_real_t)k * (temsys_real_t)0.01);
        assert(flt_complementary_process_scalar(flt, truth, 2.0f, &y) == TEMSYS_OK);
    }
    assert((float)TEMSYS_FABS(y - (temsys_real_t)2.0) < 1e-3f);
    assert(flt_complementary_deinit(flt) == TEMSYS_OK);
    printf("[PASS] test_flt_complementary_host\n");
    return 0;
}
