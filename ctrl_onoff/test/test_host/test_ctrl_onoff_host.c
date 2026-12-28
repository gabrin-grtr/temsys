/**
 * @file test_ctrl_onoff_host.c
 * @brief Host unit tests for ctrl_onoff.
 */

#include <stdio.h>
#include <assert.h>
#include <math.h>
#include "ctrl_onoff.h"

int main(void)
{
    ctrl_onoff_storage_t st;
    ctrl_onoff_handle_t ctrl = NULL;
    temsys_real_t buf[CTRL_ONOFF_BUFFER_SIZE(1)];
    const ctrl_onoff_config_t cfg = {
        .dim = 1u, .sample_period_s = 0.1f, .hysteresis = 2.0f,
        .on_output = 1.0f, .off_output = 0.0f, .safe_output = 0.0f,
        .min_on_time_s = 0.3f, .min_off_time_s = 0.2f,
        .meas_min = -50.0f, .meas_max = 150.0f,
        .memory_buffer = buf
    };
    assert(ctrl_onoff_init(&st, &cfg, &ctrl) == TEMSYS_OK);

    temsys_real_t u = 0.0f;
    /* Measurement 18 <= 20 - 1 => turns ON immediately. */
    assert(ctrl_onoff_process_scalar(ctrl, 20.0f, 18.0f, &u) == TEMSYS_OK);
    assert((float)TEMSYS_FABS(u - (temsys_real_t)1.0) < 1e-6f);

    /* Even if measurement jumps to 25, min_on_time_s=0.3 keeps it ON for 2 more steps. */
    assert(ctrl_onoff_process_scalar(ctrl, 20.0f, 25.0f, &u) == TEMSYS_OK);
    assert((float)TEMSYS_FABS(u - (temsys_real_t)1.0) < 1e-6f);
    assert(ctrl_onoff_process_scalar(ctrl, 20.0f, 25.0f, &u) == TEMSYS_OK);
    assert((float)TEMSYS_FABS(u - (temsys_real_t)1.0) < 1e-6f);
    /* After 0.3s dwell, turns OFF. */
    assert(ctrl_onoff_process_scalar(ctrl, 20.0f, 25.0f, &u) == TEMSYS_OK);
    assert((float)TEMSYS_FABS(u - (temsys_real_t)0.0) < 1e-6f);

    /* Out-of-range measurement forces safe output. */
    assert(ctrl_onoff_process_scalar(ctrl, 20.0f, 200.0f, &u) == TEMSYS_ERR_FAULT_ACTIVE);
    assert((float)TEMSYS_FABS(u - (temsys_real_t)0.0) < 1e-6f);
    assert(ctrl_onoff_deinit(ctrl) == TEMSYS_OK);
    printf("[PASS] test_ctrl_onoff_host\n");
    return 0;
}
