/**
 * @file test_obs_kalman_mcu.c
 * @brief MCU unit tests for obs_kalman (Unity).
 */

#include "unity.h"
#include "obs_kalman.h"

TEST_CASE("obs_kalman CV predict and update", "[obs][kalman]")
{
    obs_kalman_storage_t storage;
    obs_kalman_handle_t obs = NULL;
    obs_kalman_config_t config = {
        .model = OBS_KALMAN_MODEL_CV,
        .process_noise = (temsys_real_t)0.1,
        .initial_cov = (temsys_real_t)1.0,
        .gate_sigma = (temsys_real_t)5.0
    };

    TEST_ASSERT_EQUAL(TEMSYS_OK, obs_kalman_init(&storage, &config, &obs));
    TEST_ASSERT_EQUAL(TEMSYS_OK, obs_kalman_predict(obs, (temsys_real_t)0.1));
    TEST_ASSERT_EQUAL(TEMSYS_OK, obs_kalman_update(obs, (temsys_real_t)1.0, (temsys_real_t)0.05));

    temsys_real_t state[2] = { 0 };
    TEST_ASSERT_EQUAL(TEMSYS_OK, obs_kalman_get_state(obs, state));
    TEST_ASSERT_TRUE(state[0] > (temsys_real_t)0.5);
    TEST_ASSERT_EQUAL(TEMSYS_OK, obs_kalman_deinit(obs));
}
