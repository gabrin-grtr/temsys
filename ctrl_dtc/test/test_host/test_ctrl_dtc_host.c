/**
 * @file test_ctrl_dtc_host.c
 * @brief Host unit tests for ctrl_dtc.
 */

#include <stdio.h>
#include <assert.h>
#include <math.h>
#include "ctrl_dtc.h"

int main(void)
{
    enum { DELAY = 15 };
    ctrl_dtc_storage_t st;
    ctrl_dtc_handle_t dtc = NULL;
    temsys_real_t delay_buf[CTRL_DTC_BUFFER_SIZE(DELAY)];
    const temsys_real_t dt = 0.02f;
    const temsys_real_t kp = 2.0f;
    const temsys_real_t tau = 0.2f;

    const ctrl_dtc_config_t cfg = {
        .model = CTRL_DTC_MODEL_FIRST_ORDER,
        .sample_period_s = dt,
        .plant_gain = kp,
        .plant_time_constant_s = tau,
        .delay_steps = DELAY,
        .mismatch_filter_tau_s = 0.05f,
        .delay_buffer = delay_buf
    };
    assert(ctrl_dtc_init(&st, &cfg, &dtc) == TEMSYS_OK);

    /* Exact matched delayed plant: compensated output tracks undelayed model immediately. */
    const temsys_real_t a = TEMSYS_EXP(-dt / tau);
    const temsys_real_t b = kp * ((temsys_real_t)1.0 - a);
    temsys_real_t plant_ring[DELAY + 1] = { 0 };
    size_t p_head = 0u;
    temsys_real_t y_undelayed = 0.0f;

    for (int k = 0; k < 60; ++k) {
        const size_t d_idx = (p_head + (DELAY + 1u) - DELAY) % (DELAY + 1u);
        const temsys_real_t y_meas = plant_ring[d_idx];
        temsys_real_t y_comp = 0.0f;
        assert(ctrl_dtc_compensate(dtc, y_meas, &y_comp) == TEMSYS_OK);
        assert((float)TEMSYS_FABS(y_comp - y_undelayed) < 1e-4f);

        const temsys_real_t u = 1.0f;
        assert(ctrl_dtc_update_control(dtc, u) == TEMSYS_OK);

        y_undelayed = (a * y_undelayed) + (b * u);
        p_head = (p_head + 1u) % (DELAY + 1u);
        plant_ring[p_head] = y_undelayed;
    }

    temsys_real_t ym = 0.0f;
    assert(ctrl_dtc_get_model_output(dtc, &ym) == TEMSYS_OK);
    assert((float)TEMSYS_FABS(ym - (temsys_real_t)2.0) < 0.02f);
    assert(ctrl_dtc_deinit(dtc) == TEMSYS_OK);
    printf("[PASS] test_ctrl_dtc_host (ym=%.3f)\n", (double)ym);
    return 0;
}
