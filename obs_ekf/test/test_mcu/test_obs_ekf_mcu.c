/**
 * @file test_obs_ekf_mcu.c
 * @brief MCU unit tests for obs_ekf (Unity).
 */

#include "unity.h"
#include "obs_ekf.h"

static temsys_status_t mcu_predict_1d(const temsys_real_t *x,
                                      const temsys_real_t *u,
                                      temsys_real_t dt_s,
                                      temsys_real_t *out_x_next,
                                      temsys_real_t *out_f,
                                      void *ctx)
{
    (void)u;
    (void)dt_s;
    (void)ctx;
    out_x_next[0] = x[0];
    out_f[0] = (temsys_real_t)1.0;
    return TEMSYS_OK;
}

static temsys_status_t mcu_meas_1d(const temsys_real_t *x,
                                   temsys_real_t *out_h,
                                   temsys_real_t *out_h_row,
                                   void *ctx)
{
    (void)ctx;
    *out_h = x[0];
    out_h_row[0] = (temsys_real_t)1.0;
    return TEMSYS_OK;
}

TEST_CASE("obs_ekf 1D predict and update", "[obs][ekf]")
{
    obs_ekf_storage_t storage;
    obs_ekf_handle_t ekf = NULL;
    obs_ekf_config_t cfg = {
        .dim = 1u,
        .predict_fn = mcu_predict_1d,
        .process_noise_std_scalar = (temsys_real_t)0.1,
        .initial_std_scalar = (temsys_real_t)1.0
    };

    TEST_ASSERT_EQUAL(TEMSYS_OK, obs_ekf_init(&storage, &cfg, &ekf));
    TEST_ASSERT_EQUAL(TEMSYS_OK, obs_ekf_predict(ekf, NULL, (temsys_real_t)0.1));
    TEST_ASSERT_EQUAL(TEMSYS_OK, obs_ekf_update_scalar(ekf, (temsys_real_t)2.0, (temsys_real_t)0.1, mcu_meas_1d, NULL));
    temsys_real_t st = (temsys_real_t)0.0;
    TEST_ASSERT_EQUAL(TEMSYS_OK, obs_ekf_get_state(ekf, &st));
    TEST_ASSERT_TRUE(st > (temsys_real_t)1.5);
    TEST_ASSERT_EQUAL(TEMSYS_OK, obs_ekf_deinit(ekf));
}
