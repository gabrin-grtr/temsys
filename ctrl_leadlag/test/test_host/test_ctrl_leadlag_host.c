/**
 * @file test_ctrl_leadlag_host.c
 * @brief Host unit tests for ctrl_leadlag.
 */

#include <stdio.h>
#include <assert.h>
#include <math.h>
#include "ctrl_leadlag.h"

int main(void)
{
    ctrl_leadlag_storage_t st;
    ctrl_leadlag_handle_t ctrl = NULL;
    temsys_real_t buf[CTRL_LEADLAG_BUFFER_SIZE(1)];
    const ctrl_leadlag_config_t cfg = {
        .dim = 1u, .sample_period_s = 0.01f, .gain = 2.0f,
        .tau_zero_s = 0.2f, .tau_pole_s = 0.05f,
        .out_min = -20.0f, .out_max = 20.0f, .memory_buffer = buf
    };
    assert(ctrl_leadlag_init(&st, &cfg, &ctrl) == TEMSYS_OK);

    /* Step input of 1.0 gives initial lead kick > DC gain (2.0), then settles to 2.0. */
    temsys_real_t u0 = 0.0f, u = 0.0f;
    assert(ctrl_leadlag_process_scalar(ctrl, 1.0f, &u0) == TEMSYS_OK);
    assert((float)u0 > 2.5f);
    for (int k = 0; k < 100; ++k) {
        assert(ctrl_leadlag_process_scalar(ctrl, 1.0f, &u) == TEMSYS_OK);
    }
    assert((float)TEMSYS_FABS(u - (temsys_real_t)2.0) < 1e-3f);
    assert(ctrl_leadlag_deinit(ctrl) == TEMSYS_OK);
    printf("[PASS] test_ctrl_leadlag_host (u0=%.3f, u_ss=%.3f)\n", (double)u0, (double)u);
    return 0;
}
