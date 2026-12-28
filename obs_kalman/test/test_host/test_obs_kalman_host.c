/**
 * @file test_obs_kalman_host.c
 * @brief Host unit tests for obs_kalman.
 */

#include <stdio.h>
#include <assert.h>
#include <math.h>
#include "obs_kalman.h"

int main(void)
{
    /* Constant-velocity model with asynchronous updates and gating. */
    obs_kalman_storage_t st;
    obs_kalman_handle_t obs = NULL;
    const obs_kalman_config_t cfg = {
        .model = OBS_KALMAN_MODEL_CV,
        .process_noise = 0.05f,
        .initial_cov = 10.0f,
        .gate_sigma = 4.0f
    };
    assert(obs_kalman_init(&st, &cfg, &obs) == TEMSYS_OK);

    /* True trajectory: x(t) = 2.0 * t, v = 2.0. */
    temsys_real_t t = 0.0f;
    for (int k = 1; k <= 120; ++k) {
        const temsys_real_t dt = (k % 3 == 0) ? 0.02f : 0.01f;
        t += dt;
        assert(obs_kalman_predict(obs, dt) == TEMSYS_OK);
        assert(obs_kalman_update(obs, (temsys_real_t)2.0 * t, 0.01f) == TEMSYS_OK);
        if (k % 5 == 0) {
            assert(obs_kalman_update_state(obs, 1u, 2.0f, 0.05f) == TEMSYS_OK);
        }
    }

    temsys_real_t state[2] = { 0.0f, 0.0f };
    assert(obs_kalman_get_state(obs, state) == TEMSYS_OK);
    assert((float)TEMSYS_FABS(state[0] - ((temsys_real_t)2.0 * t)) < 0.05f);
    assert((float)TEMSYS_FABS(state[1] - 2.0f) < 0.1f);

    /* Innovation gating discards outlier without altering state. */
    const temsys_real_t prev_pos = state[0];
    assert(obs_kalman_update(obs, prev_pos + 100.0f, 0.01f) == TEMSYS_ERR_FAULT_ACTIVE);
    assert(obs_kalman_get_state(obs, state) == TEMSYS_OK);
    assert((float)TEMSYS_FABS(state[0] - prev_pos) < 1e-6f);

    temsys_fault_flags_t flags = TEMSYS_FAULT_NONE;
    assert(obs_kalman_get_fault_flags(obs, &flags) == TEMSYS_OK);
    assert((flags & TEMSYS_FAULT_OUT_OF_RANGE) != 0u);
    assert(obs_kalman_deinit(obs) == TEMSYS_OK);

    /* Constant-acceleration model. */
    obs_kalman_storage_t st_ca;
    obs_kalman_handle_t obs_ca = NULL;
    const obs_kalman_config_t cfg_ca = {
        .model = OBS_KALMAN_MODEL_CA,
        .process_noise = 0.02f,
        .initial_cov = 10.0f,
        .gate_sigma = 0.0f
    };
    assert(obs_kalman_init(&st_ca, &cfg_ca, &obs_ca) == TEMSYS_OK);
    for (int k = 1; k <= 150; ++k) {
        const temsys_real_t tk = (temsys_real_t)k * (temsys_real_t)0.02;
        const temsys_real_t x_true = (temsys_real_t)0.5 * (temsys_real_t)1.5 * tk * tk;
        assert(obs_kalman_predict(obs_ca, 0.02f) == TEMSYS_OK);
        assert(obs_kalman_update(obs_ca, x_true, 0.005f) == TEMSYS_OK);
    }
    temsys_real_t x_ca[3] = { 0.0f, 0.0f, 0.0f };
    temsys_real_t p_ca[9] = { 0.0f };
    assert(obs_kalman_get_state(obs_ca, x_ca) == TEMSYS_OK);
    assert(obs_kalman_get_covariance(obs_ca, p_ca) == TEMSYS_OK);
    assert((float)TEMSYS_FABS(x_ca[2] - 1.5f) < 0.1f);
    assert(p_ca[0] >= (temsys_real_t)0.0 && p_ca[4] >= (temsys_real_t)0.0 && p_ca[8] >= (temsys_real_t)0.0);
    assert(obs_kalman_deinit(obs_ca) == TEMSYS_OK);

    printf("[PASS] test_obs_kalman_host (CV v=%.3f, CA a=%.3f)\n", (double)state[1], (double)x_ca[2]);
    return 0;
}
