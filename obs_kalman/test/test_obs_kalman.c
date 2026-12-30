/**
 * @file test_obs_kalman.c
 * @brief Unit tests for obs_kalman.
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
    assert((float)TEMSYS_FABS(state[1] - (temsys_real_t)2.0) < 0.1f);

    /* Innovation gating discards outlier without altering state. */
    const temsys_real_t prev_pos = state[0];
    assert(obs_kalman_update(obs, prev_pos + (temsys_real_t)100.0, (temsys_real_t)0.01) == TEMSYS_ERR_FAULT_ACTIVE);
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
    assert((float)TEMSYS_FABS(x_ca[2] - (temsys_real_t)1.5) < 0.1f);
    assert(p_ca[0] >= (temsys_real_t)0.0 && p_ca[4] >= (temsys_real_t)0.0 && p_ca[8] >= (temsys_real_t)0.0);
    assert(obs_kalman_deinit(obs_ca) == TEMSYS_OK);

    /* Delayed update requires history buffer when delay_s > 0. */
    assert(obs_kalman_init(&st_ca, &cfg_ca, &obs_ca) == TEMSYS_OK);
    assert(obs_kalman_update_delayed(obs_ca, 0u, 1.0f, 0.01f, 0.05f) == TEMSYS_ERR_NOT_SUPPORTED);
    assert(obs_kalman_deinit(obs_ca) == TEMSYS_OK);

    /* Delayed position fusion on CV model (4-step latency = 80 ms) with undelayed velocity updates. */
    obs_kalman_storage_t st_del;
    temsys_real_t hist_buf[OBS_KALMAN_HISTORY_BUFFER_SIZE(32)];
    obs_kalman_handle_t obs_del = NULL;
    const obs_kalman_config_t cfg_del = {
        .model = OBS_KALMAN_MODEL_CV,
        .process_noise = (temsys_real_t)0.05,
        .initial_cov = (temsys_real_t)5.0,
        .gate_sigma = (temsys_real_t)4.0,
        .history_len = 32u,
        .history_buffer = hist_buf
    };
    assert(obs_kalman_init(&st_del, &cfg_del, &obs_del) == TEMSYS_OK);

    const temsys_real_t dt_d = (temsys_real_t)0.02;
    const size_t delay_steps = 4u;
    const temsys_real_t delay_s = (temsys_real_t)delay_steps * dt_d;
    temsys_real_t truth_hist[120];
    for (size_t k = 0u; k < 120u; ++k) {
        const temsys_real_t tk = (temsys_real_t)(k + 1u) * dt_d;
        truth_hist[k] = (temsys_real_t)3.0 * tk;
        assert(obs_kalman_predict(obs_del, dt_d) == TEMSYS_OK);
        if ((k % 3u) == 0u) {
            assert(obs_kalman_update_state(obs_del, 1u, (temsys_real_t)3.0, (temsys_real_t)0.05) == TEMSYS_OK);
        }
        if (k >= delay_steps && ((k % 4u) == 0u)) {
            const temsys_real_t z_delayed = truth_hist[k - delay_steps];
            assert(obs_kalman_update_delayed(obs_del, 0u, z_delayed, (temsys_real_t)0.01, delay_s) == TEMSYS_OK);
        }
    }

    temsys_real_t x_del[2] = { 0 };
    assert(obs_kalman_get_state(obs_del, x_del) == TEMSYS_OK);
    assert((float)TEMSYS_FABS(x_del[0] - truth_hist[119]) < 0.08f);
    assert((float)TEMSYS_FABS(x_del[1] - (temsys_real_t)3.0) < 0.1f);

    /* Gated delayed outlier preserves state untouched. */
    const temsys_real_t saved_pos = x_del[0];
    assert(obs_kalman_update_delayed(obs_del, 0u, saved_pos + (temsys_real_t)50.0, (temsys_real_t)0.01, delay_s) ==
           TEMSYS_ERR_FAULT_ACTIVE);
    assert(obs_kalman_get_state(obs_del, x_del) == TEMSYS_OK);
    assert((float)TEMSYS_FABS(x_del[0] - saved_pos) < 1e-6f);

    /* Delay exceeding buffered span returns TEMSYS_ERR_FAULT_ACTIVE. */
    assert(obs_kalman_update_delayed(obs_del, 0u, saved_pos, (temsys_real_t)0.01, (temsys_real_t)5.0) ==
           TEMSYS_ERR_FAULT_ACTIVE);

#if TEMSYS_ENABLE_SAFETY_CHECKS
    assert(obs_kalman_clear_fault_flags(obs_del) == TEMSYS_OK);
    assert(obs_kalman_update_delayed(obs_del, 0u, saved_pos, (temsys_real_t)0.01, (temsys_real_t)NAN) ==
           TEMSYS_ERR_NON_FINITE);
    assert(obs_kalman_get_fault_flags(obs_del, &flags) == TEMSYS_OK);
    assert((flags & TEMSYS_FAULT_NON_FINITE_INPUT) != 0u);
#endif
    assert(obs_kalman_deinit(obs_del) == TEMSYS_OK);

    /* Consecutive out-of-order delayed updates match chronological oracle. */
    obs_kalman_storage_t st_ooo;
    obs_kalman_storage_t st_ref;
    temsys_real_t ooo_buf[OBS_KALMAN_HISTORY_BUFFER_SIZE(32)];
    obs_kalman_handle_t obs_ooo = NULL;
    obs_kalman_handle_t obs_ref = NULL;
    const obs_kalman_config_t cfg_ooo = {
        .model = OBS_KALMAN_MODEL_1D,
        .process_noise = (temsys_real_t)0.05,
        .initial_cov = (temsys_real_t)10.0,
        .gate_sigma = (temsys_real_t)0.0,
        .history_len = 32u,
        .history_buffer = ooo_buf
    };
    const obs_kalman_config_t cfg_ref = {
        .model = OBS_KALMAN_MODEL_1D,
        .process_noise = (temsys_real_t)0.05,
        .initial_cov = (temsys_real_t)10.0,
        .gate_sigma = (temsys_real_t)0.0
    };
    assert(obs_kalman_init(&st_ooo, &cfg_ooo, &obs_ooo) == TEMSYS_OK);
    assert(obs_kalman_init(&st_ref, &cfg_ref, &obs_ref) == TEMSYS_OK);

    for (int k = 0; k < 10; ++k) {
        assert(obs_kalman_predict(obs_ooo, (temsys_real_t)0.01) == TEMSYS_OK);
    }
    /* Newer delayed update arrives first (t = 0.07), older arrives second (t = 0.03). */
    assert(obs_kalman_update_delayed(obs_ooo, 0u, (temsys_real_t)50.0, (temsys_real_t)1.0, (temsys_real_t)0.03) == TEMSYS_OK);
    assert(obs_kalman_update_delayed(obs_ooo, 0u, (temsys_real_t)0.0, (temsys_real_t)1.0, (temsys_real_t)0.07) == TEMSYS_OK);

    /* Chronological oracle: 3 predicts -> update(0.0) -> 4 predicts -> update(50.0) -> 3 predicts. */
    for (int k = 0; k < 3; ++k) {
        assert(obs_kalman_predict(obs_ref, (temsys_real_t)0.01) == TEMSYS_OK);
    }
    assert(obs_kalman_update(obs_ref, (temsys_real_t)0.0, (temsys_real_t)1.0) == TEMSYS_OK);
    for (int k = 0; k < 4; ++k) {
        assert(obs_kalman_predict(obs_ref, (temsys_real_t)0.01) == TEMSYS_OK);
    }
    assert(obs_kalman_update(obs_ref, (temsys_real_t)50.0, (temsys_real_t)1.0) == TEMSYS_OK);
    for (int k = 0; k < 3; ++k) {
        assert(obs_kalman_predict(obs_ref, (temsys_real_t)0.01) == TEMSYS_OK);
    }

    temsys_real_t x_ooo = (temsys_real_t)0.0;
    temsys_real_t x_ref = (temsys_real_t)0.0;
    temsys_real_t p_ooo = (temsys_real_t)0.0;
    temsys_real_t p_ref = (temsys_real_t)0.0;
    assert(obs_kalman_get_state(obs_ooo, &x_ooo) == TEMSYS_OK);
    assert(obs_kalman_get_state(obs_ref, &x_ref) == TEMSYS_OK);
    assert(obs_kalman_get_covariance(obs_ooo, &p_ooo) == TEMSYS_OK);
    assert(obs_kalman_get_covariance(obs_ref, &p_ref) == TEMSYS_OK);
    assert((float)TEMSYS_FABS(x_ooo - x_ref) < 1e-4f);
    assert((float)TEMSYS_FABS(p_ooo - p_ref) < 1e-4f);
    assert(obs_kalman_deinit(obs_ooo) == TEMSYS_OK);
    assert(obs_kalman_deinit(obs_ref) == TEMSYS_OK);

    printf("PASS  test_obs_kalman \xe2\x94\x82 CV v=%.3f, CA a=%.3f, delayed_x=%.3f vs %.3f, ooo=%.4f vs %.4f\n",
           (double)state[1], (double)x_ca[2], (double)x_del[0], (double)truth_hist[119],
           (double)x_ooo, (double)x_ref);
    return 0;
}
