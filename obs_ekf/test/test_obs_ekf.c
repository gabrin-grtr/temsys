/**
 * @file test_obs_ekf.c
 * @brief Unit and numerical stability tests for obs_ekf.
 */

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "obs_ekf.h"

/* Nonlinear 2-state constant-velocity range tracker:
 * x = [p, v], range measurement h(x) = sqrt(p^2 + height^2). */
static temsys_status_t cv_predict_fn(const temsys_real_t *x,
                                     const temsys_real_t *u,
                                     temsys_real_t dt_s,
                                     temsys_real_t *out_x_next,
                                     temsys_real_t *out_f,
                                     void *ctx)
{
    (void)u;
    (void)ctx;
    out_x_next[0] = x[0] + (x[1] * dt_s);
    out_x_next[1] = x[1];
    out_f[0] = (temsys_real_t)1.0;
    out_f[1] = dt_s;
    out_f[2] = (temsys_real_t)0.0;
    out_f[3] = (temsys_real_t)1.0;
    return TEMSYS_OK;
}

static temsys_status_t range_meas_fn(const temsys_real_t *x,
                                     temsys_real_t *out_h,
                                     temsys_real_t *out_h_row,
                                     void *ctx)
{
    const temsys_real_t height = *(const temsys_real_t *)ctx;
    const temsys_real_t r = TEMSYS_SQRT((x[0] * x[0]) + (height * height));
    *out_h = r;
    out_h_row[0] = x[0] / r;
    out_h_row[1] = (temsys_real_t)0.0;
    return TEMSYS_OK;
}

static void test_nonlinear_range_tracking_and_gating(void)
{
    const temsys_real_t dt = (temsys_real_t)0.05;
    temsys_real_t height = (temsys_real_t)10.0;
    const temsys_real_t q_std[2] = { (temsys_real_t)0.05, (temsys_real_t)0.2 };
    const temsys_real_t init_std[2] = { (temsys_real_t)5.0, (temsys_real_t)2.0 };

    obs_ekf_storage_t storage;
    obs_ekf_handle_t ekf = NULL;
    obs_ekf_config_t cfg = {
        .dim = 2u,
        .predict_fn = cv_predict_fn,
        .user_ctx = NULL,
        .process_noise_std = q_std,
        .initial_std = init_std,
        .gate_sigma = (temsys_real_t)5.0
    };

    assert(obs_ekf_init(&storage, &cfg, &ekf) == TEMSYS_OK);
    const temsys_real_t x0[2] = { (temsys_real_t)5.0, (temsys_real_t)0.0 };
    assert(obs_ekf_set_state(ekf, x0) == TEMSYS_OK);

    /* True trajectory: p(t) = 5 + 2*t */
    for (int k = 1; k <= 120; ++k) {
        const temsys_real_t t = (temsys_real_t)k * dt;
        const temsys_real_t p_true = (temsys_real_t)5.0 + ((temsys_real_t)2.0 * t);
        const temsys_real_t z = TEMSYS_SQRT((p_true * p_true) + (height * height));
        assert(obs_ekf_predict(ekf, NULL, dt) == TEMSYS_OK);
        assert(obs_ekf_update_scalar(ekf, z, (temsys_real_t)0.05, range_meas_fn, &height) == TEMSYS_OK);
    }

    temsys_real_t est[2] = { 0 };
    assert(obs_ekf_get_state(ekf, est) == TEMSYS_OK);
    const temsys_real_t expected_p = (temsys_real_t)5.0 + ((temsys_real_t)2.0 * (temsys_real_t)120.0 * dt);
    assert(TEMSYS_FABS(est[0] - expected_p) < (temsys_real_t)0.2);
    assert(TEMSYS_FABS(est[1] - (temsys_real_t)2.0) < (temsys_real_t)0.2);

#if TEMSYS_ENABLE_SAFETY_CHECKS
    /* Outlier rejected by innovation gating without mutating state */
    assert(obs_ekf_update_scalar(ekf, (temsys_real_t)500.0, (temsys_real_t)0.05, range_meas_fn, &height) ==
           TEMSYS_ERR_FAULT_ACTIVE);
    temsys_fault_flags_t flags = TEMSYS_FAULT_NONE;
    assert(obs_ekf_get_fault_flags(ekf, &flags) == TEMSYS_OK);
    assert((flags & TEMSYS_FAULT_OUT_OF_RANGE) != 0u);
    temsys_real_t after[2] = { 0 };
    assert(obs_ekf_get_state(ekf, after) == TEMSYS_OK);
    assert(TEMSYS_FABS(after[0] - est[0]) < (temsys_real_t)1e-6);
#endif

    assert(obs_ekf_deinit(ekf) == TEMSYS_OK);
    printf("PASS  test_nonlinear_range_tracking_and_gating \xe2\x94\x82 p=%.3f vs %.3f, v=%.3f\n",
           (double)est[0], (double)expected_p, (double)est[1]);
}

static void test_ill_conditioned_float32_stability(void)
{
    /* Extreme conditioning: P0 = 1e6 (std = 1e3), R = 1e-4 (std = 1e-2) over 5000 steps. */
    const temsys_real_t dt = (temsys_real_t)0.01;
    temsys_real_t height = (temsys_real_t)2.0;

    obs_ekf_storage_t storage;
    obs_ekf_handle_t ekf = NULL;
    obs_ekf_config_t cfg = {
        .dim = 2u,
        .predict_fn = cv_predict_fn,
        .process_noise_std_scalar = (temsys_real_t)1e-3,
        .initial_std_scalar = (temsys_real_t)1e3,
        .gate_sigma = (temsys_real_t)0.0
    };
    assert(obs_ekf_init(&storage, &cfg, &ekf) == TEMSYS_OK);
    const temsys_real_t x0[2] = { (temsys_real_t)1.0, (temsys_real_t)0.0 };
    assert(obs_ekf_set_state(ekf, x0) == TEMSYS_OK);

    for (int k = 0; k < 5000; ++k) {
        const temsys_real_t z = TEMSYS_SQRT(((temsys_real_t)3.0 * (temsys_real_t)3.0) + (height * height));
        assert(obs_ekf_predict(ekf, NULL, dt) == TEMSYS_OK);
        assert(obs_ekf_update_scalar(ekf, z, (temsys_real_t)1e-2, range_meas_fn, &height) == TEMSYS_OK);
    }

    temsys_real_t p[4] = { 0 };
    assert(obs_ekf_get_covariance(ekf, p) == TEMSYS_OK);
    /* Symmetry and positive semi-definiteness must hold: P00 >= 0, P11 >= 0, det(P) >= 0. */
    assert(TEMSYS_ISFINITE(p[0]) && TEMSYS_ISFINITE(p[3]));
    assert(p[0] >= (temsys_real_t)0.0 && p[3] >= (temsys_real_t)0.0);
    assert(TEMSYS_FABS(p[1] - p[2]) < (temsys_real_t)1e-6);
    assert(((p[0] * p[3]) - (p[1] * p[2])) >= (temsys_real_t)-1e-9);

    temsys_real_t est[2] = { 0 };
    assert(obs_ekf_get_state(ekf, est) == TEMSYS_OK);
    assert(TEMSYS_FABS(est[0] - (temsys_real_t)3.0) < (temsys_real_t)0.05);
    assert(obs_ekf_deinit(ekf) == TEMSYS_OK);

#if TEMSYS_ENABLE_DYNAMIC_ALLOC
    obs_ekf_handle_t dyn = NULL;
    assert(obs_ekf_create(&cfg, &dyn) == TEMSYS_OK);
    assert(obs_ekf_destroy(dyn) == TEMSYS_OK);
#endif

    printf("PASS  test_ill_conditioned_float32_stability   \xe2\x94\x82 p00=%.3e, p11=%.3e, est=%.4f\n",
           (double)p[0], (double)p[3], (double)est[0]);
}

static temsys_status_t scaled_id_predict_fn(const temsys_real_t *x,
                                            const temsys_real_t *u,
                                            temsys_real_t dt_s,
                                            temsys_real_t *out_x_next,
                                            temsys_real_t *out_f,
                                            void *ctx)
{
    (void)u;
    (void)dt_s;
    const temsys_real_t scale = *(const temsys_real_t *)ctx;
    out_x_next[0] = x[0];
    out_x_next[1] = x[1];
    out_f[0] = scale;
    out_f[1] = (temsys_real_t)0.0;
    out_f[2] = (temsys_real_t)0.0;
    out_f[3] = scale;
    return TEMSYS_OK;
}

static void test_large_jacobian_overflow_safety(void)
{
#if TEMSYS_USE_DOUBLE
    temsys_real_t f_safe = (temsys_real_t)1e140;
    temsys_real_t f_overflow = (temsys_real_t)1e200;
#else
    temsys_real_t f_safe = (temsys_real_t)1e15;
    temsys_real_t f_overflow = (temsys_real_t)1e22;
#endif
    temsys_real_t f_scale = f_safe;
    obs_ekf_storage_t storage;
    obs_ekf_handle_t ekf = NULL;
    obs_ekf_config_t cfg = {
        .dim = 2u,
        .predict_fn = scaled_id_predict_fn,
        .user_ctx = &f_scale,
        .process_noise_std_scalar = (temsys_real_t)0.1,
        .initial_std_scalar = (temsys_real_t)1.0,
        .gate_sigma = (temsys_real_t)0.0
    };
    assert(obs_ekf_init(&storage, &cfg, &ekf) == TEMSYS_OK);
    const temsys_real_t x0[2] = { (temsys_real_t)1.5, (temsys_real_t)-2.5 };
    assert(obs_ekf_set_state(ekf, x0) == TEMSYS_OK);

    /* Large Jacobian whose covariance P = F * P * F^T stays finite must succeed cleanly. */
    assert(obs_ekf_predict(ekf, NULL, (temsys_real_t)0.01) == TEMSYS_OK);
    temsys_real_t p_mat[4] = { 0 };
    assert(obs_ekf_get_covariance(ekf, p_mat) == TEMSYS_OK);
    assert(TEMSYS_ISFINITE(p_mat[0]) && TEMSYS_ISFINITE(p_mat[3]));
    assert(p_mat[0] > (temsys_real_t)0.0 && p_mat[3] > (temsys_real_t)0.0);

    /* Reset and test a Jacobian whose covariance overflows: must reject without poisoning state. */
    assert(obs_ekf_reset(ekf) == TEMSYS_OK);
    assert(obs_ekf_set_state(ekf, x0) == TEMSYS_OK);
    f_scale = f_overflow;
    assert(obs_ekf_predict(ekf, NULL, (temsys_real_t)0.01) == TEMSYS_ERR_NON_FINITE);
    temsys_fault_flags_t flags = TEMSYS_FAULT_NONE;
    assert(obs_ekf_get_fault_flags(ekf, &flags) == TEMSYS_OK);
    assert((flags & TEMSYS_FAULT_NON_FINITE_INPUT) != 0u);

    temsys_real_t x_after[2] = { 0 };
    assert(obs_ekf_get_state(ekf, x_after) == TEMSYS_OK);
    assert(obs_ekf_get_covariance(ekf, p_mat) == TEMSYS_OK);
    assert(TEMSYS_ISFINITE(x_after[0]) && TEMSYS_ISFINITE(x_after[1]));
    assert(TEMSYS_ISFINITE(p_mat[0]) && TEMSYS_ISFINITE(p_mat[3]));
    assert(TEMSYS_FABS(x_after[0] - x0[0]) < (temsys_real_t)1e-6);
    assert(obs_ekf_deinit(ekf) == TEMSYS_OK);

    printf("PASS  test_large_jacobian_overflow_safety      \xe2\x94\x82 safe=%.1e, ovf=%.1e guarded\n",
           (double)f_safe, (double)f_overflow);
}

static temsys_status_t tiny_h_meas_fn(const temsys_real_t *x,
                                      temsys_real_t *out_h,
                                      temsys_real_t *out_h_row,
                                      void *ctx)
{
    (void)x;
    const temsys_real_t h0 = *(const temsys_real_t *)ctx;
    *out_h = (temsys_real_t)0.0;
    out_h_row[0] = h0;
    out_h_row[1] = (temsys_real_t)0.0;
    return TEMSYS_OK;
}

static void test_potter_state_update_overflow_safety(void)
{
#if TEMSYS_USE_DOUBLE
    const temsys_real_t init_std = (temsys_real_t)1e150;
    temsys_real_t h0 = (temsys_real_t)1e-150;
    const temsys_real_t meas = (temsys_real_t)1e250;
#else
    const temsys_real_t init_std = (temsys_real_t)1e18;
    temsys_real_t h0 = (temsys_real_t)1e-18;
    const temsys_real_t meas = (temsys_real_t)1e30;
#endif
    obs_ekf_storage_t storage;
    obs_ekf_handle_t ekf = NULL;
    obs_ekf_config_t cfg = {
        .dim = 2u,
        .predict_fn = cv_predict_fn,
        .process_noise_std_scalar = (temsys_real_t)0.0,
        .initial_std_scalar = init_std,
        .gate_sigma = (temsys_real_t)0.0
    };
    assert(obs_ekf_init(&storage, &cfg, &ekf) == TEMSYS_OK);
    const temsys_real_t x0[2] = { (temsys_real_t)2.0, (temsys_real_t)-1.0 };
    assert(obs_ekf_set_state(ekf, x0) == TEMSYS_OK);

    /* Product k_nu * sv[0] overflows even though k_nu and sv[0] are individually finite. */
    assert(obs_ekf_update_scalar(ekf, meas, (temsys_real_t)1.0, tiny_h_meas_fn, &h0) == TEMSYS_ERR_NON_FINITE);
    temsys_fault_flags_t flags = TEMSYS_FAULT_NONE;
    assert(obs_ekf_get_fault_flags(ekf, &flags) == TEMSYS_OK);
    assert((flags & TEMSYS_FAULT_NON_FINITE_INPUT) != 0u);

    temsys_real_t x_after[2] = { 0 };
    assert(obs_ekf_get_state(ekf, x_after) == TEMSYS_OK);
    assert(TEMSYS_ISFINITE(x_after[0]) && TEMSYS_ISFINITE(x_after[1]));
    assert(TEMSYS_FABS(x_after[0] - x0[0]) < (temsys_real_t)1e-6);
    assert(TEMSYS_FABS(x_after[1] - x0[1]) < (temsys_real_t)1e-6);
    assert(obs_ekf_deinit(ekf) == TEMSYS_OK);

    printf("PASS  test_potter_state_update_overflow_safety \xe2\x94\x82 k_nu*sv overflow guarded\n");
}

int main(void)
{
    printf("obs_ekf\n\xe2\x94\x80\xe2\x94\x80\xe2\x94\x80\xe2\x94\x80\xe2\x94\x80\xe2\x94\x80\xe2\x94\x80\n");
    test_nonlinear_range_tracking_and_gating();
    test_ill_conditioned_float32_stability();
    test_large_jacobian_overflow_safety();
    test_potter_state_update_overflow_safety();
    return 0;
}
