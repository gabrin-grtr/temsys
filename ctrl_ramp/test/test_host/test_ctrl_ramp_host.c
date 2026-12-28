/**
 * @file test_ctrl_ramp_host.c
 * @brief Host unit tests for ctrl_ramp.
 */

#include <stdio.h>
#include <assert.h>
#include <math.h>
#include "ctrl_ramp.h"

int main(void)
{
    /* Asymmetric slew-rate ramp. */
    ctrl_ramp_storage_t st;
    ctrl_ramp_handle_t ramp = NULL;
    temsys_real_t buf[CTRL_RAMP_BUFFER_SIZE(1)];
    const ctrl_ramp_config_t cfg = {
        .dim = 1u, .sample_period_s = 0.1f, .max_rise_rate_per_s = 2.0f,
        .max_fall_rate_per_s = 4.0f, .memory_buffer = buf
    };
    assert(ctrl_ramp_init(&st, &cfg, &ramp) == TEMSYS_OK);
    temsys_real_t y = 0.0f;
    assert(ctrl_ramp_process_scalar(ramp, 10.0f, &y) == TEMSYS_OK);
    assert((float)TEMSYS_FABS(y - (temsys_real_t)0.2) < 1e-5f);
    assert(ctrl_ramp_process_scalar(ramp, -10.0f, &y) == TEMSYS_OK);
    assert((float)TEMSYS_FABS(y - (-(temsys_real_t)0.2)) < 1e-5f);
    assert(ctrl_ramp_deinit(ramp) == TEMSYS_OK);

    /* Trapezoidal profile without overshoot. */
    ctrl_ramp_storage_t st_t;
    ctrl_ramp_handle_t trap = NULL;
    temsys_real_t buf_t[CTRL_RAMP_BUFFER_SIZE(1)];
    const ctrl_ramp_config_t cfg_t = {
        .dim = 1u, .sample_period_s = 0.01f, .max_rise_rate_per_s = 5.0f,
        .max_accel_per_s2 = 10.0f, .memory_buffer = buf_t
    };
    assert(ctrl_ramp_init(&st_t, &cfg_t, &trap) == TEMSYS_OK);
    for (int k = 0; k < 400; ++k) {
        assert(ctrl_ramp_process_scalar(trap, 10.0f, &y) == TEMSYS_OK);
        assert((float)y <= 10.05f);
    }
    assert((float)TEMSYS_FABS(y - (temsys_real_t)10.0) < 0.02f);
    assert(ctrl_ramp_deinit(trap) == TEMSYS_OK);
    printf("[PASS] test_ctrl_ramp_host\n");
    return 0;
}
