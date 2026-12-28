/**
 * @file test_flt_median_host.c
 * @brief Host unit tests for flt_median.
 */

#include <stdio.h>
#include <assert.h>
#include <math.h>
#include "flt_median.h"

int main(void)
{
    flt_median_storage_t storage;
    flt_median_handle_t flt = NULL;
    temsys_real_t buf[FLT_MEDIAN_BUFFER_SIZE(1, 5)];
    const flt_median_config_t cfg = { .dim = 1u, .window_size = 5u, .memory_buffer = buf };
    assert(flt_median_init(&storage, &cfg, &flt) == TEMSYS_OK);

    const temsys_real_t seq[7] = { 10.0f, 10.1f, 999.0f, 10.2f, 9.9f, 10.0f, 10.1f };
    temsys_real_t y = 0.0f;
    for (int i = 0; i < 7; ++i) {
        assert(flt_median_process_scalar(flt, seq[i], &y) == TEMSYS_OK);
        assert((float)TEMSYS_FABS(y - (temsys_real_t)10.0) < 0.3f);
    }

    assert(flt_median_process_scalar(flt, (temsys_real_t)NAN, &y) == TEMSYS_ERR_NON_FINITE);
    temsys_fault_flags_t flags = TEMSYS_FAULT_NONE;
    assert(flt_median_get_fault_flags(flt, &flags) == TEMSYS_OK);
    assert((flags & TEMSYS_FAULT_NON_FINITE_INPUT) != 0u);
    assert(flt_median_deinit(flt) == TEMSYS_OK);
    printf("[PASS] test_flt_median_host\n");
    return 0;
}
