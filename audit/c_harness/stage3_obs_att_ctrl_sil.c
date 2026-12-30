#include "audit_common.h"
#include "att_madgwick.h"
#include "att_mahony.h"
#include "ctrl_autotune.h"
#include "ctrl_dtc.h"
#include "ctrl_imc.h"
#include "ctrl_leadlag.h"
#include "ctrl_onoff.h"
#include "ctrl_pid.h"
#include "ctrl_ramp.h"
#include "obs_ekf.h"
#include "obs_kalman.h"
#include "sim_metrics.h"
#include "sim_plant.h"
#include "sim_rls.h"
#include "sim_sensor.h"
#include "sim_signal.h"

/* Sylvester criterion for strict positive definiteness of a dim x dim symmetric matrix (dim <= 3). */
static bool is_spd_small(const temsys_real_t *p, size_t dim, long double *out_asym)
{
    long double asym = 0.0L;
    for (size_t r = 0; r < dim; ++r) {
        for (size_t c = 0; c < dim; ++c) {
            if (!isfinite((double)p[r * dim + c])) {
                *out_asym = 1e30L;
                return false;
            }
            long double d = fabsl((long double)p[r * dim + c] - (long double)p[c * dim + r]);
            if (d > asym) asym = d;
        }
    }
    *out_asym = asym;
    long double m1 = (long double)p[0];
    if (m1 <= 0.0L) return false;
    if (dim == 1u) return true;
    long double m2 = (long double)p[0] * (long double)p[dim + 1u]
                   - (long double)p[1] * (long double)p[dim];
    if (m2 <= 0.0L) return false;
    if (dim == 2u) return true;
    long double a00 = p[0], a01 = p[1], a02 = p[2];
    long double a10 = p[3], a11 = p[4], a12 = p[5];
    long double a20 = p[6], a21 = p[7], a22 = p[8];
    long double m3 = a00 * (a11 * a22 - a12 * a21)
                   - a01 * (a10 * a22 - a12 * a20)
                   + a02 * (a10 * a21 - a11 * a20);
    return m3 > 0.0L;
}

/* ==================== 1. obs_kalman ==================== */
static uint64_t audit_obs_kalman(void)
{
    audit_ctx_t ctx;
    audit_ctx_init(&ctx, "obs_kalman");
    audit_rng_t rng = { 0x31001ULL };

    /* 1D, CV, CA oracle comparison + SPD/symmetry under wide R sweep */
    const double r_vals[] = { 1e-6, 1e-2, 1.0, 1e4 };
    const obs_kalman_model_t models[] = { OBS_KALMAN_MODEL_1D, OBS_KALMAN_MODEL_CV, OBS_KALMAN_MODEL_CA };

    for (size_t mi = 0; mi < 3; ++mi) {
        size_t dim = (size_t)models[mi];
        for (size_t ri = 0; ri < 4; ++ri) {
            ctx.cases_run++;
            obs_kalman_storage_t st;
            obs_kalman_config_t cfg = {
                .model = models[mi],
                .process_noise = (temsys_real_t)0.5,
                .initial_cov = (temsys_real_t)2.0,
                .gate_sigma = (temsys_real_t)0.0
            };
            obs_kalman_handle_t h = NULL;
            audit_record(&ctx, obs_kalman_init(&st, &cfg, &h) == TEMSYS_OK, "kf_init", "init failed");

            /* Independent long-double oracle */
            long double x[3] = { 0, 0, 0 };
            long double P[3][3] = { { 0 } };
            for (size_t i = 0; i < dim; ++i) P[i][i] = 2.0L;
            const long double dt = 0.01L;
            const long double q = 0.5L;
            const long double R = (long double)(temsys_real_t)r_vals[ri];

            bool spd_ok = true;
            long double max_asym = 0.0L;
            for (int k = 0; k < 400; ++k) {
                temsys_real_t z = (temsys_real_t)(1.0 + 0.5 * (double)k * (double)dt
                                                  + 0.25 * (double)k * (double)k * (double)dt * (double)dt
                                                  + 0.01 * audit_rng_normal(&rng));
                audit_record(&ctx, obs_kalman_predict(h, (temsys_real_t)dt) == TEMSYS_OK, "kf_pred", "predict failed");
                audit_record(&ctx, obs_kalman_update(h, z, (temsys_real_t)r_vals[ri]) == TEMSYS_OK, "kf_upd", "update failed");

                /* Oracle predict */
                long double F[3][3] = { { 1, 0, 0 }, { 0, 1, 0 }, { 0, 0, 1 } };
                if (dim >= 2) F[0][1] = dt;
                if (dim == 3) { F[0][2] = 0.5L * dt * dt; F[1][2] = dt; }
                long double xn[3] = { 0, 0, 0 };
                for (size_t i = 0; i < dim; ++i)
                    for (size_t j = 0; j < dim; ++j) xn[i] += F[i][j] * x[j];
                memcpy(x, xn, sizeof(x));

                long double Q[3][3] = { { 0 } };
                if (dim == 1) {
                    Q[0][0] = q * dt;
                } else if (dim == 2) {
                    long double dt2 = dt * dt, dt3 = dt2 * dt;
                    Q[0][0] = q * dt3 / 3.0L; Q[0][1] = q * dt2 / 2.0L;
                    Q[1][0] = q * dt2 / 2.0L; Q[1][1] = q * dt;
                } else {
                    long double dt2 = dt * dt, dt3 = dt2 * dt, dt4 = dt3 * dt, dt5 = dt4 * dt;
                    Q[0][0] = q * dt5 / 20.0L; Q[0][1] = q * dt4 / 8.0L; Q[0][2] = q * dt3 / 6.0L;
                    Q[1][0] = Q[0][1];         Q[1][1] = q * dt3 / 3.0L; Q[1][2] = q * dt2 / 2.0L;
                    Q[2][0] = Q[0][2];         Q[2][1] = Q[1][2];        Q[2][2] = q * dt;
                }
                long double FP[3][3] = { { 0 } }, Pn[3][3] = { { 0 } };
                for (size_t i = 0; i < dim; ++i)
                    for (size_t j = 0; j < dim; ++j)
                        for (size_t l = 0; l < dim; ++l) FP[i][j] += F[i][l] * P[l][j];
                for (size_t i = 0; i < dim; ++i)
                    for (size_t j = 0; j < dim; ++j) {
                        Pn[i][j] = Q[i][j];
                        for (size_t l = 0; l < dim; ++l) Pn[i][j] += FP[i][l] * F[j][l];
                    }
                /* Oracle Joseph update on H = [1, 0, 0] */
                long double S = Pn[0][0] + R;
                long double K[3] = { 0 };
                for (size_t i = 0; i < dim; ++i) K[i] = Pn[i][0] / S;
                long double innov = (long double)z - x[0];
                for (size_t i = 0; i < dim; ++i) x[i] += K[i] * innov;
                long double IKH[3][3] = { { 1, 0, 0 }, { 0, 1, 0 }, { 0, 0, 1 } };
                for (size_t i = 0; i < dim; ++i) IKH[i][0] -= K[i];
                long double T[3][3] = { { 0 } };
                for (size_t i = 0; i < dim; ++i)
                    for (size_t j = 0; j < dim; ++j)
                        for (size_t l = 0; l < dim; ++l) T[i][j] += IKH[i][l] * Pn[l][j];
                for (size_t i = 0; i < dim; ++i)
                    for (size_t j = 0; j < dim; ++j) {
                        long double v = K[i] * R * K[j];
                        for (size_t l = 0; l < dim; ++l) v += T[i][l] * IKH[j][l];
                        P[i][j] = v;
                    }

                temsys_real_t p_out[9];
                obs_kalman_get_covariance(h, p_out);
                long double asym = 0.0L;
                if (!is_spd_small(p_out, dim, &asym)) spd_ok = false;
                if (asym > max_asym) max_asym = asym;
            }
            temsys_real_t x_out[3] = { 0 };
            obs_kalman_get_state(h, x_out);
            for (size_t i = 0; i < dim; ++i) {
                audit_check_near(&ctx, "kf_state_vs_oracle", (long double)x_out[i], x[i],
                                 AUDIT_TIER_B_REL * 50.0L, AUDIT_TIER_B_REL * 50.0L);
            }
            audit_record(&ctx, spd_ok, "kf_cov_spd", "covariance lost positive-definiteness");
            audit_record(&ctx, max_asym <= AUDIT_TIER_B_ASYM, "kf_cov_symmetry", "covariance asymmetry exceeded tier B");
        }
    }

    /* Extreme ill-conditioned R = 1e-12 + 50,000-step soak + OOB state_index + innovation gate */
    ctx.cases_run++;
    obs_kalman_storage_t st;
    obs_kalman_config_t cfg = { .model = OBS_KALMAN_MODEL_CA, .process_noise = (temsys_real_t)0.0,
                                .initial_cov = (temsys_real_t)1e6, .gate_sigma = (temsys_real_t)3.0 };
    obs_kalman_handle_t h = NULL;
    obs_kalman_init(&st, &cfg, &h);
    audit_record(&ctx, obs_kalman_update_state(h, 3u, (temsys_real_t)1.0, (temsys_real_t)0.1) == TEMSYS_ERR_INVALID_ARG,
                 "kf_oob_state_idx", "state_index=3 accepted");
    audit_record(&ctx, obs_kalman_update(h, (temsys_real_t)1.0, (temsys_real_t)0.0) == TEMSYS_ERR_INVALID_ARG,
                 "kf_zero_R", "R=0 accepted");
    /* Gate rejection test */
    obs_kalman_config_t gcfg = { .model = OBS_KALMAN_MODEL_1D, .process_noise = (temsys_real_t)0.01,
                                 .initial_cov = (temsys_real_t)1.0, .gate_sigma = (temsys_real_t)3.0 };
    obs_kalman_init(&st, &gcfg, &h);
    temsys_real_t x_before = 0, x_after = 0;
    obs_kalman_get_state(h, &x_before);
    temsys_status_t st_gate = obs_kalman_update(h, (temsys_real_t)100.0, (temsys_real_t)1.0);
    obs_kalman_get_state(h, &x_after);
    audit_record(&ctx, st_gate == TEMSYS_ERR_FAULT_ACTIVE && x_after == x_before,
                 "kf_innovation_gate", "outlier not gated or mutated state");

    /* 50,000-step soak on CA with Q=1e-4, R=1e-4 checking SPD throughout */
    obs_kalman_config_t scfg = { .model = OBS_KALMAN_MODEL_CA, .process_noise = (temsys_real_t)1e-4,
                                 .initial_cov = (temsys_real_t)10.0, .gate_sigma = (temsys_real_t)0.0 };
    obs_kalman_init(&st, &scfg, &h);
    bool soak_spd = true;
    for (int k = 0; k < 50000; ++k) {
        obs_kalman_predict(h, (temsys_real_t)0.002);
        obs_kalman_update(h, (temsys_real_t)sin(0.002 * k), (temsys_real_t)1e-4);
        if ((k % 1000) == 0) {
            temsys_real_t p_out[9];
            long double asym = 0;
            obs_kalman_get_covariance(h, p_out);
            if (!is_spd_small(p_out, 3u, &asym)) soak_spd = false;
        }
    }
    audit_record(&ctx, soak_spd, "kf_50k_soak_spd", "covariance lost SPD in 50k soak");

    /* --- 1B. v0.7.0 obs_kalman_update_delayed verification --- */
    {
        /* Exact equivalence oracle: in-order update at k=10 then 10 predicts vs 10 predicts then delayed update */
        temsys_real_t hbuf[OBS_KALMAN_HISTORY_BUFFER_SIZE(32)];
        obs_kalman_storage_t st_ref, st_del;
        obs_kalman_config_t cfg_ref = { .model = OBS_KALMAN_MODEL_CV, .process_noise = (temsys_real_t)0.2,
                                        .initial_cov = (temsys_real_t)2.0, .gate_sigma = (temsys_real_t)0.0,
                                        .history_len = 0u, .history_buffer = NULL };
        obs_kalman_config_t cfg_del = cfg_ref;
        cfg_del.history_len = 32u;
        cfg_del.history_buffer = hbuf;
        obs_kalman_handle_t h_ref = NULL, h_del = NULL;
        ctx.cases_run++;
        audit_record(&ctx, obs_kalman_init(&st_ref, &cfg_ref, &h_ref) == TEMSYS_OK, "kf_del_ref_init", "init failed");
        audit_record(&ctx, obs_kalman_init(&st_del, &cfg_del, &h_del) == TEMSYS_OK, "kf_del_init", "init failed");

        const temsys_real_t dt = (temsys_real_t)0.01;
        for (int k = 0; k < 10; ++k) {
            obs_kalman_predict(h_ref, dt);
            obs_kalman_predict(h_del, dt);
        }
        /* Reference gets measurement at t=0.10 s, delayed filter waits until t=0.20 s */
        obs_kalman_update(h_ref, (temsys_real_t)1.25, (temsys_real_t)0.05);
        for (int k = 0; k < 10; ++k) {
            obs_kalman_predict(h_ref, dt);
            obs_kalman_predict(h_del, dt);
        }
        audit_record(&ctx, obs_kalman_update_delayed(h_del, 0u, (temsys_real_t)1.25,
                                                     (temsys_real_t)0.05, (temsys_real_t)0.10) == TEMSYS_OK,
                     "kf_del_apply", "delayed update failed");
        temsys_real_t xr[2], xd[2], pr[4], pd[4];
        obs_kalman_get_state(h_ref, xr);
        obs_kalman_get_state(h_del, xd);
        obs_kalman_get_covariance(h_ref, pr);
        obs_kalman_get_covariance(h_del, pd);
        for (int i = 0; i < 2; ++i) {
            audit_check_near(&ctx, "kf_del_state_equiv", (long double)xd[i], (long double)xr[i],
                             AUDIT_TIER_B_REL * 20.0L, AUDIT_TIER_B_REL * 20.0L);
        }
        for (int i = 0; i < 4; ++i) {
            audit_check_near(&ctx, "kf_del_cov_equiv", (long double)pd[i], (long double)pr[i],
                             AUDIT_TIER_B_REL * 20.0L, AUDIT_TIER_B_REL * 20.0L);
        }

        /* Circular history wraparound (>6x wraps) + out-of-window rejection */
        ctx.cases_run++;
        temsys_real_t hbuf16[OBS_KALMAN_HISTORY_BUFFER_SIZE(16)];
        obs_kalman_config_t cfg_wrap = cfg_ref;
        cfg_wrap.history_len = 16u;
        cfg_wrap.history_buffer = hbuf16;
        obs_kalman_init(&st_del, &cfg_wrap, &h_del);
        for (int k = 0; k < 100; ++k) {
            obs_kalman_predict(h_del, dt);
        }
        audit_record(&ctx, obs_kalman_update_delayed(h_del, 0u, (temsys_real_t)2.0,
                                                     (temsys_real_t)0.1, (temsys_real_t)0.05) == TEMSYS_OK,
                     "kf_del_wrap_in_window", "delayed update failed after wraparound");
        obs_kalman_get_state(h_del, xr);
        temsys_status_t st_old = obs_kalman_update_delayed(h_del, 0u, (temsys_real_t)9.0,
                                                           (temsys_real_t)0.1, (temsys_real_t)0.50);
        obs_kalman_get_state(h_del, xd);
        audit_record(&ctx, st_old == TEMSYS_ERR_FAULT_ACTIVE && memcmp(xr, xd, sizeof(xr)) == 0,
                     "kf_del_beyond_window", "out-of-window delay not rejected or mutated state");

        /* Disabled history with delay > 0 vs delay == 0 + negative/NaN delay */
        ctx.cases_run++;
        audit_record(&ctx, obs_kalman_update_delayed(h_ref, 0u, (temsys_real_t)1.0,
                                                     (temsys_real_t)0.1, (temsys_real_t)0.05) == TEMSYS_ERR_NOT_SUPPORTED,
                     "kf_del_disabled_err", "delay>0 accepted with history_len=0");
        audit_record(&ctx, obs_kalman_update_delayed(h_ref, 0u, (temsys_real_t)1.0,
                                                     (temsys_real_t)0.1, (temsys_real_t)0.0) == TEMSYS_OK,
                     "kf_del_zero_delay_ok", "delay=0 rejected with history_len=0");
        audit_record(&ctx, obs_kalman_update_delayed(h_del, 0u, (temsys_real_t)1.0,
                                                     (temsys_real_t)0.1, (temsys_real_t)-0.01) == TEMSYS_ERR_INVALID_ARG,
                     "kf_del_neg_delay", "negative delay accepted");
        obs_kalman_clear_fault_flags(h_del);
        temsys_status_t st_nan_d = obs_kalman_update_delayed(h_del, 0u, (temsys_real_t)1.0,
                                                             (temsys_real_t)0.1, audit_make_qnan());
        temsys_fault_flags_t f_nan_d = TEMSYS_FAULT_NONE;
        obs_kalman_get_fault_flags(h_del, &f_nan_d);
        audit_record(&ctx, st_nan_d == TEMSYS_ERR_NON_FINITE && (f_nan_d & TEMSYS_FAULT_NON_FINITE_INPUT) != 0u,
                     "kf_del_nan_delay", "NaN delay not rejected as non-finite with NON_FINITE_INPUT fault flag");

        /* Full-ring wraparound + boundary delay (best_steps_back == history_len - 1) + same-timestamp updates */
        ctx.cases_run++;
        temsys_real_t hbuf4[OBS_KALMAN_HISTORY_BUFFER_SIZE(4)];
        obs_kalman_config_t cfg_ring4 = cfg_ref;
        cfg_ring4.history_len = 4u;
        cfg_ring4.history_buffer = hbuf4;
        obs_kalman_init(&st_ref, &cfg_ref, &h_ref);
        obs_kalman_init(&st_del, &cfg_ring4, &h_del);
        for (int k = 0; k < 7; ++k) obs_kalman_predict(h_ref, dt);
        obs_kalman_update(h_ref, (temsys_real_t)4.0, (temsys_real_t)0.2);
        for (int k = 0; k < 3; ++k) obs_kalman_predict(h_ref, dt);
        for (int k = 0; k < 10; ++k) obs_kalman_predict(h_del, dt);
        temsys_status_t st_bnd = obs_kalman_update_delayed(h_del, 0u, (temsys_real_t)4.0,
                                                           (temsys_real_t)0.2, (temsys_real_t)0.03);
        obs_kalman_get_state(h_ref, xr);
        obs_kalman_get_state(h_del, xd);
        audit_record(&ctx, st_bnd == TEMSYS_OK && fabsl((long double)xd[0] - (long double)xr[0]) < 1e-4L,
                     "kf_del_full_ring_boundary", "full-ring boundary delayed update diverged from oracle");

        /* Two delayed updates arriving for the exact same past timestamp */
        ctx.cases_run++;
        obs_kalman_init(&st_ref, &cfg_ref, &h_ref);
        obs_kalman_init(&st_del, &cfg_del, &h_del);
        for (int k = 0; k < 4; ++k) obs_kalman_predict(h_ref, dt);
        obs_kalman_update(h_ref, (temsys_real_t)6.0, (temsys_real_t)0.5);
        obs_kalman_update(h_ref, (temsys_real_t)8.0, (temsys_real_t)0.5);
        for (int k = 0; k < 6; ++k) obs_kalman_predict(h_ref, dt);
        for (int k = 0; k < 10; ++k) obs_kalman_predict(h_del, dt);
        obs_kalman_update_delayed(h_del, 0u, (temsys_real_t)6.0, (temsys_real_t)0.5, (temsys_real_t)0.06);
        obs_kalman_update_delayed(h_del, 0u, (temsys_real_t)8.0, (temsys_real_t)0.5, (temsys_real_t)0.06);
        obs_kalman_get_state(h_ref, xr);
        obs_kalman_get_state(h_del, xd);
        audit_record(&ctx, fabsl((long double)xd[0] - (long double)xr[0]) < 1e-4L,
                     "kf_del_same_timestamp_pair", "two delayed updates at identical delay diverged from oracle");

        /* Interleaved in-order measurement preservation test:
         * Predict 5 -> in-order update z_mid=10.0 at t=0.05 -> predict 5 -> delayed update z_old=0.0 at t=0.02 (delay=0.08).
         * Compare against exact chronological replay (z_old at t=0.02, z_mid at t=0.05). */
        ctx.cases_run++;
        obs_kalman_init(&st_ref, &cfg_ref, &h_ref);
        obs_kalman_init(&st_del, &cfg_del, &h_del);
        for (int k = 0; k < 2; ++k) obs_kalman_predict(h_ref, dt);
        obs_kalman_update(h_ref, (temsys_real_t)0.0, (temsys_real_t)0.5);
        for (int k = 0; k < 3; ++k) obs_kalman_predict(h_ref, dt);
        obs_kalman_update(h_ref, (temsys_real_t)10.0, (temsys_real_t)0.01);
        for (int k = 0; k < 5; ++k) obs_kalman_predict(h_ref, dt);

        for (int k = 0; k < 5; ++k) obs_kalman_predict(h_del, dt);
        obs_kalman_update(h_del, (temsys_real_t)10.0, (temsys_real_t)0.01);
        for (int k = 0; k < 5; ++k) obs_kalman_predict(h_del, dt);
        obs_kalman_update_delayed(h_del, 0u, (temsys_real_t)0.0, (temsys_real_t)0.5, (temsys_real_t)0.08);
        obs_kalman_get_state(h_ref, xr);
        obs_kalman_get_state(h_del, xd);
        char imsg[128];
        snprintf(imsg, sizeof(imsg), "interleaved z_mid=10.0 lost on rewind: got x=%.4f vs chrono oracle x=%.4f",
                 (double)xd[0], (double)xr[0]);
        audit_record(&ctx, fabsl((long double)xd[0] - (long double)xr[0]) < 0.5L,
                     "kf_del_preserves_interleaved_updates", imsg);

        /* Consecutive out-of-order delayed updates:
         * 10 predicts -> delayed #1 (z1=50.0, R=0.01, delay=0.03) -> delayed #2 (z2=0.0, R=1.0, delay=0.07).
         * Exact chronological replay applies z2 at t=0.03 then z1 at t=0.07 (state stays near 50.0). */
        ctx.cases_run++;
        obs_kalman_init(&st_ref, &cfg_ref, &h_ref);
        obs_kalman_init(&st_del, &cfg_del, &h_del);
        for (int k = 0; k < 3; ++k) obs_kalman_predict(h_ref, dt);
        obs_kalman_update(h_ref, (temsys_real_t)0.0, (temsys_real_t)1.0);
        for (int k = 0; k < 4; ++k) obs_kalman_predict(h_ref, dt);
        obs_kalman_update(h_ref, (temsys_real_t)50.0, (temsys_real_t)0.01);
        for (int k = 0; k < 3; ++k) obs_kalman_predict(h_ref, dt);

        for (int k = 0; k < 10; ++k) obs_kalman_predict(h_del, dt);
        obs_kalman_update_delayed(h_del, 0u, (temsys_real_t)50.0, (temsys_real_t)0.01, (temsys_real_t)0.03);
        obs_kalman_update_delayed(h_del, 0u, (temsys_real_t)0.0, (temsys_real_t)1.0, (temsys_real_t)0.07);
        obs_kalman_get_state(h_ref, xr);
        obs_kalman_get_state(h_del, xd);
        snprintf(imsg, sizeof(imsg),
                 "earlier delayed update erased prior delayed z1=50.0: got x=%.4f vs chrono oracle x=%.4f",
                 (double)xd[0], (double)xr[0]);
        audit_record(&ctx, fabsl((long double)xd[0] - (long double)xr[0]) < 1.0L,
                     "kf_del_preserves_prior_delayed", imsg);

        /* Dynamic create/destroy with internal history allocation under ASan/LSan */
#if TEMSYS_ENABLE_DYNAMIC_ALLOC
        ctx.cases_run++;
        obs_kalman_config_t cfg_dyn = cfg_ref;
        cfg_dyn.history_len = 24u;
        cfg_dyn.history_buffer = NULL;
        obs_kalman_handle_t h_dyn = NULL;
        audit_heap_trap_disarm();
        audit_record(&ctx, obs_kalman_create(&cfg_dyn, &h_dyn) == TEMSYS_OK, "kf_del_dyn_create", "create failed");
        for (int k = 0; k < 30; ++k) obs_kalman_predict(h_dyn, dt);
        audit_record(&ctx, obs_kalman_update_delayed(h_dyn, 0u, (temsys_real_t)1.0,
                                                     (temsys_real_t)0.1, (temsys_real_t)0.05) == TEMSYS_OK,
                     "kf_del_dyn_apply", "delayed update failed on dynamic instance");
        audit_record(&ctx, obs_kalman_destroy(h_dyn) == TEMSYS_OK, "kf_del_dyn_destroy", "destroy failed");
        audit_heap_trap_arm();
#endif
    }

    audit_ctx_summary(&ctx);
    return ctx.checks_failed;
}

/* ==================== 1C. v0.7.0 obs_ekf (Square-Root EKF) ==================== */
static bool is_psd_cholesky_6(const temsys_real_t *p, size_t dim, long double *out_asym, long double *out_min_diag)
{
    long double asym = 0.0L;
    long double L[6][6] = { { 0 } };
    long double min_d = 1e30L;
    for (size_t r = 0; r < dim; ++r) {
        for (size_t c = 0; c < dim; ++c) {
            if (!isfinite((double)p[r * dim + c])) {
                *out_asym = 1e30L;
                *out_min_diag = -1.0L;
                return false;
            }
            long double d = fabsl((long double)p[r * dim + c] - (long double)p[c * dim + r]);
            if (d > asym) asym = d;
        }
    }
    *out_asym = asym;
    for (size_t i = 0; i < dim; ++i) {
        for (size_t j = 0; j <= i; ++j) {
            long double sum = (long double)p[i * dim + j];
            for (size_t k = 0; k < j; ++k) sum -= L[i][k] * L[j][k];
            if (i == j) {
                if (sum < min_d) min_d = sum;
                if (sum < -1e-11L) {
                    *out_min_diag = min_d;
                    return false;
                }
                L[i][j] = (sum > 0.0L) ? sqrtl(sum) : 0.0L;
            } else {
                L[i][j] = (L[j][j] > 1e-18L) ? (sum / L[j][j]) : 0.0L;
            }
        }
    }
    *out_min_diag = min_d;
    return true;
}

typedef struct {
    size_t dim;
    int fail_mode; /* 0=ok, 1=return err, 2=NaN x, 3=NaN F */
} ekf_lin_ctx_t;

static temsys_status_t ekf_cv_predict(const temsys_real_t *x, const temsys_real_t *u,
                                      temsys_real_t dt_s, temsys_real_t *out_x,
                                      temsys_real_t *out_f, void *user_ctx)
{
    (void)u;
    const ekf_lin_ctx_t *c = (const ekf_lin_ctx_t *)user_ctx;
    if (c->fail_mode == 1) return TEMSYS_ERR_FAULT_ACTIVE;
    size_t d = c->dim;
    memset(out_f, 0, sizeof(temsys_real_t) * d * d);
    for (size_t i = 0; i < d; ++i) {
        out_f[i * d + i] = (temsys_real_t)1.0;
        out_x[i] = x[i];
    }
    /* Pairwise CV kinematics: (x0,v0), (x1,v1), (x2,v2) */
    for (size_t p = 0; p + 1u < d; p += 2u) {
        out_x[p] = x[p] + x[p + 1u] * dt_s;
        out_f[p * d + (p + 1u)] = dt_s;
    }
    if (c->fail_mode == 2) out_x[0] = audit_make_qnan();
    if (c->fail_mode == 3) out_f[0] = audit_make_inf(false);
    if (c->fail_mode == 4) {
#if TEMSYS_USE_DOUBLE
        temsys_real_t huge_f = (temsys_real_t)1.0e200;
#else
        temsys_real_t huge_f = (temsys_real_t)1.0e22;
#endif
        for (size_t i = 0; i < d; ++i) out_f[i * d + i] = huge_f;
    }
    return TEMSYS_OK;
}

static temsys_status_t ekf_range_meas(const temsys_real_t *x, temsys_real_t *out_h,
                                      temsys_real_t *out_h_row, void *user_ctx)
{
    int fail = user_ctx ? *(const int *)user_ctx : 0;
    if (fail == 1) return TEMSYS_ERR_FAULT_ACTIVE;
    temsys_real_t px = x[0], py = x[2];
    temsys_real_t r = TEMSYS_SQRT(px * px + py * py);
    *out_h = r;
    out_h_row[0] = (r > (temsys_real_t)1e-6) ? (px / r) : (temsys_real_t)0.0;
    out_h_row[1] = (temsys_real_t)0.0;
    out_h_row[2] = (r > (temsys_real_t)1e-6) ? (py / r) : (temsys_real_t)0.0;
    out_h_row[3] = (temsys_real_t)0.0;
    if (fail == 2) *out_h = audit_make_qnan();
    if (fail == 3) out_h_row[0] = audit_make_qnan();
    if (fail == 4) { out_h_row[0] = out_h_row[1] = out_h_row[2] = out_h_row[3] = (temsys_real_t)0.0; }
    if (fail == 5) {
#if TEMSYS_USE_DOUBLE
        out_h_row[0] = (temsys_real_t)1.0e200;
#else
        out_h_row[0] = (temsys_real_t)1.0e22;
#endif
    }
    if (fail == 6) {
        *out_h = (temsys_real_t)0.0;
        out_h_row[1] = out_h_row[2] = out_h_row[3] = (temsys_real_t)0.0;
#if TEMSYS_USE_DOUBLE
        out_h_row[0] = (temsys_real_t)1.0e-150;
#else
        out_h_row[0] = (temsys_real_t)1.0e-18;
#endif
    }
    return TEMSYS_OK;
}

static temsys_status_t ekf_bearing_meas(const temsys_real_t *x, temsys_real_t *out_h,
                                        temsys_real_t *out_h_row, void *user_ctx)
{
    (void)user_ctx;
    temsys_real_t px = x[0], py = x[2];
    temsys_real_t r2 = px * px + py * py;
    *out_h = TEMSYS_ATAN2(py, px);
    out_h_row[0] = (r2 > (temsys_real_t)1e-8) ? (-py / r2) : (temsys_real_t)0.0;
    out_h_row[1] = (temsys_real_t)0.0;
    out_h_row[2] = (r2 > (temsys_real_t)1e-8) ? (px / r2) : (temsys_real_t)0.0;
    out_h_row[3] = (temsys_real_t)0.0;
    return TEMSYS_OK;
}

static temsys_status_t ekf_pos0_meas(const temsys_real_t *x, temsys_real_t *out_h,
                                     temsys_real_t *out_h_row, void *user_ctx)
{
    size_t d = *(const size_t *)user_ctx;
    *out_h = x[0];
    memset(out_h_row, 0, sizeof(temsys_real_t) * d);
    out_h_row[0] = (temsys_real_t)1.0;
    return TEMSYS_OK;
}

static uint64_t audit_obs_ekf(void)
{
    audit_ctx_t ctx;
    audit_ctx_init(&ctx, "obs_ekf");
    audit_rng_t rng = { 0xE7F001ULL };

    /* 1. Nonlinear 2D Range-Bearing (dim=4) vs independent long-double EKF Joseph oracle */
    {
        ctx.cases_run++;
        ekf_lin_ctx_t pctx = { .dim = 4u, .fail_mode = 0 };
        obs_ekf_storage_t st;
        obs_ekf_config_t cfg;
        memset(&cfg, 0, sizeof(cfg));
        cfg.dim = 4u;
        cfg.predict_fn = ekf_cv_predict;
        cfg.user_ctx = &pctx;
        cfg.process_noise_std_scalar = (temsys_real_t)0.05;
        cfg.initial_std_scalar = (temsys_real_t)1.5;
        cfg.gate_sigma = (temsys_real_t)0.0;
        obs_ekf_handle_t ekf = NULL;
        audit_record(&ctx, obs_ekf_init(&st, &cfg, &ekf) == TEMSYS_OK, "ekf_4d_init", "init failed");

        temsys_real_t x0[4] = { 10.0f, 1.0f, 5.0f, -0.5f };
        obs_ekf_set_state(ekf, x0);

        /* Independent long-double EKF oracle */
        long double xo[4] = { 10.0L, 1.0L, 5.0L, -0.5L };
        long double Po[4][4] = { { 0 } };
        for (int i = 0; i < 4; ++i) Po[i][i] = 1.5L * 1.5L;
        const long double dt = 0.02L;
        const long double qstd = 0.05L;
        const long double r_rng = 0.1L, r_brg = 0.01L;

        bool psd_ok = true;
        long double max_asym = 0.0L;
        long double tx = 10.5L, tvx = 1.2L, ty = 4.6L, tvy = -0.3L;

        for (int k = 0; k < 300; ++k) {
            tx += tvx * dt; ty += tvy * dt;
            temsys_real_t z_r = (temsys_real_t)(sqrtl(tx*tx + ty*ty) + 0.05 * audit_rng_normal(&rng));
            temsys_real_t z_b = (temsys_real_t)(atan2l(ty, tx) + 0.005 * audit_rng_normal(&rng));

            audit_record(&ctx, obs_ekf_predict(ekf, NULL, (temsys_real_t)dt) == TEMSYS_OK, "ekf_pred", "predict failed");
            audit_record(&ctx, obs_ekf_update_scalar(ekf, z_r, (temsys_real_t)r_rng, ekf_range_meas, NULL) == TEMSYS_OK,
                         "ekf_upd_r", "range update failed");
            audit_record(&ctx, obs_ekf_update_scalar(ekf, z_b, (temsys_real_t)r_brg, ekf_bearing_meas, NULL) == TEMSYS_OK,
                         "ekf_upd_b", "bearing update failed");

            /* Oracle predict: F*P*F^T + diag((qstd*sqrt(dt))^2) */
            long double F[4][4] = { { 1, dt, 0, 0 }, { 0, 1, 0, 0 }, { 0, 0, 1, dt }, { 0, 0, 0, 1 } };
            xo[0] += xo[1] * dt; xo[2] += xo[3] * dt;
            long double FP[4][4] = { { 0 } }, Pn[4][4] = { { 0 } };
            for (int i = 0; i < 4; ++i)
                for (int j = 0; j < 4; ++j)
                    for (int l = 0; l < 4; ++l) FP[i][j] += F[i][l] * Po[l][j];
            for (int i = 0; i < 4; ++i)
                for (int j = 0; j < 4; ++j) {
                    Pn[i][j] = (i == j) ? (qstd * qstd * dt) : 0.0L;
                    for (int l = 0; l < 4; ++l) Pn[i][j] += FP[i][l] * F[j][l];
                }
            memcpy(Po, Pn, sizeof(Po));

            /* Oracle sequential Joseph updates (range then bearing) */
            for (int m = 0; m < 2; ++m) {
                long double h_val, H[4] = { 0 };
                long double Rvar;
                long double zm;
                if (m == 0) {
                    long double r = sqrtl(xo[0]*xo[0] + xo[2]*xo[2]);
                    h_val = r; H[0] = xo[0] / r; H[2] = xo[2] / r; Rvar = r_rng * r_rng; zm = (long double)z_r;
                } else {
                    long double r2 = xo[0]*xo[0] + xo[2]*xo[2];
                    h_val = atan2l(xo[2], xo[0]); H[0] = -xo[2] / r2; H[2] = xo[0] / r2; Rvar = r_brg * r_brg; zm = (long double)z_b;
                }
                long double Ph[4] = { 0 }, S_inn = Rvar;
                for (int i = 0; i < 4; ++i) {
                    for (int j = 0; j < 4; ++j) Ph[i] += Po[i][j] * H[j];
                    S_inn += H[i] * Ph[i];
                }
                long double K[4];
                for (int i = 0; i < 4; ++i) { K[i] = Ph[i] / S_inn; xo[i] += K[i] * (zm - h_val); }
                long double IKH[4][4] = { { 0 } }, T[4][4] = { { 0 } }, Pu[4][4] = { { 0 } };
                for (int i = 0; i < 4; ++i)
                    for (int j = 0; j < 4; ++j) IKH[i][j] = ((i == j) ? 1.0L : 0.0L) - K[i] * H[j];
                for (int i = 0; i < 4; ++i)
                    for (int j = 0; j < 4; ++j)
                        for (int l = 0; l < 4; ++l) T[i][j] += IKH[i][l] * Po[l][j];
                for (int i = 0; i < 4; ++i)
                    for (int j = 0; j < 4; ++j) {
                        long double v = K[i] * Rvar * K[j];
                        for (int l = 0; l < 4; ++l) v += T[i][l] * IKH[j][l];
                        Pu[i][j] = v;
                    }
                memcpy(Po, Pu, sizeof(Po));
            }

            temsys_real_t p_out[16], s_out[16];
            obs_ekf_get_covariance(ekf, p_out);
            obs_ekf_get_sqrt_covariance(ekf, s_out);
            long double asym = 0, mind = 0;
            if (!is_psd_cholesky_6(p_out, 4u, &asym, &mind)) psd_ok = false;
            if (asym > max_asym) max_asym = asym;
            /* Check P == S * S^T consistency on final step */
            if (k == 299) {
                for (int i = 0; i < 4; ++i)
                    for (int j = 0; j < 4; ++j) {
                        long double sst = 0.0L;
                        for (int l = 0; l < 4; ++l) sst += (long double)s_out[i*4+l] * (long double)s_out[j*4+l];
                        audit_check_near(&ctx, "ekf_p_equals_sst", (long double)p_out[i*4+j], sst,
                                         AUDIT_TIER_B_REL, AUDIT_TIER_B_REL);
                        audit_check_near(&ctx, "ekf_p_vs_oracle", (long double)p_out[i*4+j], Po[i][j],
                                         AUDIT_TIER_B_REL * 50.0L, AUDIT_TIER_B_REL * 50.0L);
                    }
                temsys_real_t x_out[4];
                obs_ekf_get_state(ekf, x_out);
                for (int i = 0; i < 4; ++i) {
                    audit_check_near(&ctx, "ekf_x_vs_oracle", (long double)x_out[i], xo[i],
                                     AUDIT_TIER_B_REL * 50.0L, AUDIT_TIER_B_REL * 50.0L);
                }
            }
        }
        audit_record(&ctx, psd_ok, "ekf_4d_cov_psd", "covariance lost PSD in 4D nonlinear run");
        audit_record(&ctx, max_asym <= AUDIT_TIER_B_ASYM, "ekf_4d_cov_sym", "covariance asymmetry exceeded Tier B");
    }

    /* 2. Max dimension dim=6 stress + zero process noise + tiny R=1e-5 + unobservable H=0 */
    {
        ctx.cases_run++;
        ekf_lin_ctx_t pctx = { .dim = 6u, .fail_mode = 0 };
        obs_ekf_storage_t st;
        obs_ekf_config_t cfg;
        memset(&cfg, 0, sizeof(cfg));
        cfg.dim = 6u;
        cfg.predict_fn = ekf_cv_predict;
        cfg.user_ctx = &pctx;
        cfg.process_noise_std_scalar = (temsys_real_t)0.0; /* zero process noise */
        cfg.initial_std_scalar = (temsys_real_t)10.0;
        obs_ekf_handle_t ekf = NULL;
        audit_record(&ctx, obs_ekf_init(&st, &cfg, &ekf) == TEMSYS_OK, "ekf_6d_init", "6D init failed");

        size_t d6 = 6u;
        bool ok6 = true;
        for (int k = 0; k < 500; ++k) {
            if (obs_ekf_predict(ekf, NULL, (temsys_real_t)0.01) != TEMSYS_OK) ok6 = false;
            if (obs_ekf_update_scalar(ekf, (temsys_real_t)(0.1 * k), (temsys_real_t)1e-5, ekf_pos0_meas, &d6) != TEMSYS_OK) ok6 = false;
        }
        temsys_real_t p6[36];
        obs_ekf_get_covariance(ekf, p6);
        long double asym6 = 0, mind6 = 0;
        bool psd6 = is_psd_cholesky_6(p6, 6u, &asym6, &mind6);
        audit_record(&ctx, ok6 && psd6, "ekf_6d_zero_q_tiny_r_psd", "6D EKF failed or lost PSD with Q=0, R=1e-5");
    }

    /* 3. Callback fault containment, NaN rejection, H=0 unobservable, gating, and invalid args */
    {
        ctx.cases_run++;
        ekf_lin_ctx_t pctx = { .dim = 4u, .fail_mode = 0 };
        obs_ekf_storage_t st;
        obs_ekf_config_t cfg;
        memset(&cfg, 0, sizeof(cfg));
        cfg.dim = 4u;
        cfg.predict_fn = ekf_cv_predict;
        cfg.user_ctx = &pctx;
        cfg.process_noise_std_scalar = (temsys_real_t)0.1;
        cfg.initial_std_scalar = (temsys_real_t)1.0;
        cfg.gate_sigma = (temsys_real_t)3.0;
        obs_ekf_handle_t ekf = NULL;
        obs_ekf_init(&st, &cfg, &ekf);
        temsys_real_t x0[4] = { 3.0f, 0.5f, 4.0f, -0.2f };
        obs_ekf_set_state(ekf, x0);

        temsys_real_t x_snap[4], p_snap[16], x_now[4], p_now[16];
        obs_ekf_get_state(ekf, x_snap);
        obs_ekf_get_covariance(ekf, p_snap);

        /* predict_fn returns error / NaN x / Inf F -> state & cov must remain identical */
        pctx.fail_mode = 1;
        audit_record(&ctx, obs_ekf_predict(ekf, NULL, (temsys_real_t)0.01) == TEMSYS_ERR_FAULT_ACTIVE, "ekf_pred_cb_err", "error not propagated");
        pctx.fail_mode = 2;
        audit_record(&ctx, obs_ekf_predict(ekf, NULL, (temsys_real_t)0.01) == TEMSYS_ERR_NON_FINITE, "ekf_pred_cb_nan_x", "NaN x accepted");
        pctx.fail_mode = 3;
        audit_record(&ctx, obs_ekf_predict(ekf, NULL, (temsys_real_t)0.01) == TEMSYS_ERR_NON_FINITE, "ekf_pred_cb_inf_f", "Inf F accepted");
        pctx.fail_mode = 0;

        /* meas_fn returns error / NaN h / NaN H */
        int mf = 1;
        audit_record(&ctx, obs_ekf_update_scalar(ekf, 5.0f, 0.1f, ekf_range_meas, &mf) == TEMSYS_ERR_FAULT_ACTIVE, "ekf_meas_cb_err", "err not propagated");
        mf = 2;
        audit_record(&ctx, obs_ekf_update_scalar(ekf, 5.0f, 0.1f, ekf_range_meas, &mf) == TEMSYS_ERR_NON_FINITE, "ekf_meas_cb_nan_h", "NaN h accepted");
        mf = 3;
        audit_record(&ctx, obs_ekf_update_scalar(ekf, 5.0f, 0.1f, ekf_range_meas, &mf) == TEMSYS_ERR_NON_FINITE, "ekf_meas_cb_nan_H", "NaN H accepted");

        /* Outlier gated */
        mf = 0;
        audit_record(&ctx, obs_ekf_update_scalar(ekf, 500.0f, 0.1f, ekf_range_meas, &mf) == TEMSYS_ERR_FAULT_ACTIVE, "ekf_gate_reject", "outlier not gated");

        obs_ekf_get_state(ekf, x_now);
        obs_ekf_get_covariance(ekf, p_now);
        audit_record(&ctx, memcmp(x_snap, x_now, sizeof(x_snap)) == 0 && memcmp(p_snap, p_now, sizeof(p_snap)) == 0,
                     "ekf_faults_immutable", "state or covariance mutated during rejected/faulted calls");

        /* Unobservable H = 0 must succeed cleanly without NaN */
        mf = 4;
        audit_record(&ctx, obs_ekf_update_scalar(ekf, 5.0f, 0.1f, ekf_range_meas, &mf) == TEMSYS_OK, "ekf_unobs_H0", "H=0 failed");
        obs_ekf_get_covariance(ekf, p_now);
        long double asym0 = 0, mind0 = 0;
        audit_record(&ctx, is_psd_cholesky_6(p_now, 4u, &asym0, &mind0), "ekf_unobs_H0_psd", "H=0 corrupted covariance");

        /* Invalid dimension & parameter checks */
        obs_ekf_config_t bad = cfg;
        bad.dim = 0u; audit_record(&ctx, obs_ekf_init(&st, &bad, &ekf) == TEMSYS_ERR_INVALID_ARG, "ekf_dim0", "dim=0 accepted");
        bad.dim = 7u; audit_record(&ctx, obs_ekf_init(&st, &bad, &ekf) == TEMSYS_ERR_INVALID_ARG, "ekf_dim7", "dim=7 accepted");
        bad.dim = 4u; bad.predict_fn = NULL;
        audit_record(&ctx, obs_ekf_init(&st, &bad, &ekf) == TEMSYS_ERR_INVALID_ARG, "ekf_null_fn", "NULL predict_fn accepted");
        bad.predict_fn = ekf_cv_predict; bad.process_noise_std_scalar = (temsys_real_t)-1.0;
        audit_record(&ctx, obs_ekf_init(&st, &bad, &ekf) == TEMSYS_ERR_INVALID_ARG, "ekf_neg_q", "negative Q accepted");

        /* Extreme meas_std_r overflow check (R = 1e25f where R^2 overflows float32) */
        ctx.cases_run++;
        obs_ekf_init(&st, &cfg, &ekf);
        obs_ekf_set_state(ekf, x0);
        mf = 0;
#if TEMSYS_USE_DOUBLE
        temsys_real_t huge_r = (temsys_real_t)1.0e200;
#else
        temsys_real_t huge_r = (temsys_real_t)1.0e25;
#endif
        temsys_status_t st_hr = obs_ekf_update_scalar(ekf, 5.0f, huge_r, ekf_range_meas, &mf);
        obs_ekf_get_state(ekf, x_now);
        obs_ekf_get_covariance(ekf, p_now);
        bool hr_finite = isfinite((double)x_now[0]) && isfinite((double)p_now[0]);
        audit_record(&ctx, (st_hr != TEMSYS_OK) || hr_finite, "ekf_huge_r_no_nan",
                     "obs_ekf_update_scalar overflowed R^2 and produced NaN/Inf state or covariance");

        /* Scaled Givens QR overflow on large finite Jacobian F -> must reject and preserve state */
        ctx.cases_run++;
        obs_ekf_init(&st, &cfg, &ekf);
        obs_ekf_set_state(ekf, x0);
        obs_ekf_get_state(ekf, x_snap);
        obs_ekf_get_covariance(ekf, p_snap);
        pctx.fail_mode = 4;
        temsys_status_t st_hf = obs_ekf_predict(ekf, NULL, (temsys_real_t)0.01);
        pctx.fail_mode = 0;
        obs_ekf_get_state(ekf, x_now);
        obs_ekf_get_covariance(ekf, p_now);
        temsys_fault_flags_t f_hf = TEMSYS_FAULT_NONE;
        obs_ekf_get_fault_flags(ekf, &f_hf);
        bool hf_finite = true;
        for (int i = 0; i < 16; ++i) if (!isfinite((double)p_now[i])) hf_finite = false;
        audit_record(&ctx, st_hf == TEMSYS_ERR_NON_FINITE && hf_finite &&
                     (f_hf & TEMSYS_FAULT_NON_FINITE_INPUT) != 0u &&
                     memcmp(x_snap, x_now, sizeof(x_snap)) == 0 &&
                     memcmp(p_snap, p_now, sizeof(p_snap)) == 0,
                     "ekf_predict_huge_f_no_nan",
                     "obs_ekf_predict did not cleanly reject overflowing Jacobian F with preserved state");

        /* Potter update overflow on large finite H -> must not emit NaN with TEMSYS_OK */
        ctx.cases_run++;
        obs_ekf_init(&st, &cfg, &ekf);
        obs_ekf_set_state(ekf, x0);
        mf = 5;
        temsys_status_t st_hh = obs_ekf_update_scalar(ekf, 5.0f, 1.0f, ekf_range_meas, &mf);
        obs_ekf_get_state(ekf, x_now);
        obs_ekf_get_covariance(ekf, p_now);
        bool hh_finite = isfinite((double)x_now[0]) && isfinite((double)p_now[0]);
        audit_record(&ctx, (st_hh != TEMSYS_OK) || hh_finite, "ekf_update_huge_h_no_nan",
                     "obs_ekf_update_scalar returned TEMSYS_OK with NaN/Inf state/cov on large finite H");

        /* Potter state-update product overflow: finite k_nu * finite sv[i] -> Inf in ekf->x while returning TEMSYS_OK */
        ctx.cases_run++;
        obs_ekf_config_t cfg_bigs = cfg;
        cfg_bigs.gate_sigma = (temsys_real_t)0.0;
#if TEMSYS_USE_DOUBLE
        cfg_bigs.initial_std_scalar = (temsys_real_t)1.0e150;
        temsys_real_t big_z = (temsys_real_t)1.0e250;
#else
        cfg_bigs.initial_std_scalar = (temsys_real_t)1.0e18;
        temsys_real_t big_z = (temsys_real_t)1.0e30;
#endif
        obs_ekf_init(&st, &cfg_bigs, &ekf);
        obs_ekf_set_state(ekf, x0);
        mf = 6;
        temsys_status_t st_kx = obs_ekf_update_scalar(ekf, big_z, (temsys_real_t)1.0, ekf_range_meas, &mf);
        obs_ekf_get_state(ekf, x_now);
        obs_ekf_get_covariance(ekf, p_now);
        bool kx_finite = true;
        for (int i = 0; i < 4; ++i) if (!isfinite((double)x_now[i])) kx_finite = false;
        for (int i = 0; i < 16; ++i) if (!isfinite((double)p_now[i])) kx_finite = false;
        audit_record(&ctx, (st_kx != TEMSYS_OK) || kx_finite, "ekf_potter_state_update_overflow",
                     "obs_ekf_update_scalar returned TEMSYS_OK while writing non-finite state/cov on k_nu * sv overflow");

        /* Scaled Givens QR overflow on huge process_noise_std -> must reject and preserve state */
        ctx.cases_run++;
        obs_ekf_config_t cfg_bigq = cfg;
#if TEMSYS_USE_DOUBLE
        cfg_bigq.process_noise_std_scalar = (temsys_real_t)1.0e200;
#else
        cfg_bigq.process_noise_std_scalar = (temsys_real_t)1.0e22;
#endif
        obs_ekf_init(&st, &cfg_bigq, &ekf);
        obs_ekf_set_state(ekf, x0);
        obs_ekf_get_state(ekf, x_snap);
        obs_ekf_get_covariance(ekf, p_snap);
        temsys_status_t st_hq = obs_ekf_predict(ekf, NULL, (temsys_real_t)1.0);
        obs_ekf_get_state(ekf, x_now);
        obs_ekf_get_covariance(ekf, p_now);
        audit_record(&ctx, st_hq == TEMSYS_ERR_NON_FINITE &&
                     memcmp(x_snap, x_now, sizeof(x_snap)) == 0 &&
                     memcmp(p_snap, p_now, sizeof(p_snap)) == 0,
                     "ekf_predict_huge_q_no_nan",
                     "obs_ekf_predict did not cleanly reject overflowing process noise Q with preserved state");

        /* Dynamic create/destroy lifecycle for obs_ekf under ASan/LSan */
#if TEMSYS_ENABLE_DYNAMIC_ALLOC
        ctx.cases_run++;
        obs_ekf_handle_t ekf_dyn = NULL;
        audit_heap_trap_disarm();
        audit_record(&ctx, obs_ekf_create(&cfg, &ekf_dyn) == TEMSYS_OK, "ekf_dyn_create", "create failed");
        audit_record(&ctx, obs_ekf_predict(ekf_dyn, NULL, (temsys_real_t)0.01) == TEMSYS_OK, "ekf_dyn_pred", "predict failed");
        audit_record(&ctx, obs_ekf_destroy(ekf_dyn) == TEMSYS_OK, "ekf_dyn_destroy", "destroy failed");
        audit_heap_trap_arm();
#endif
    }

    audit_ctx_summary(&ctx);
    return ctx.checks_failed;
}

/* ==================== 2. att_madgwick & att_mahony ==================== */
static void quat_mul_ld(const long double a[4], const long double b[4], long double out[4])
{
    out[0] = a[0]*b[0] - a[1]*b[1] - a[2]*b[2] - a[3]*b[3];
    out[1] = a[0]*b[1] + a[1]*b[0] + a[2]*b[3] - a[3]*b[2];
    out[2] = a[0]*b[2] - a[1]*b[3] + a[2]*b[0] + a[3]*b[1];
    out[3] = a[0]*b[3] + a[1]*b[2] - a[2]*b[1] + a[3]*b[0];
}

/* Rotate world vector v_w into body frame: v_b = q^* * v_w * q */
static void rotate_world_to_body_ld(const long double q[4], const long double vw[3], long double vb[3])
{
    long double qconj[4] = { q[0], -q[1], -q[2], -q[3] };
    long double vq[4] = { 0.0L, vw[0], vw[1], vw[2] };
    long double t[4], r[4];
    quat_mul_ld(qconj, vq, t);
    quat_mul_ld(t, q, r);
    vb[0] = r[1]; vb[1] = r[2]; vb[2] = r[3];
}

static long double geodesic_deg(const att_quat_t *q_est, const long double q_true[4])
{
    long double dot = fabsl((long double)q_est->q0 * q_true[0] + (long double)q_est->q1 * q_true[1]
                          + (long double)q_est->q2 * q_true[2] + (long double)q_est->q3 * q_true[3]);
    if (dot > 1.0L) dot = 1.0L;
    return 2.0L * acosl(dot) * (180.0L / AUDIT_PI_L);
}

static uint64_t audit_att_estimators(void)
{
    audit_ctx_t ctx;
    audit_ctx_init(&ctx, "att_madgwick_mahony");

    const double dt = 0.005; /* 200 Hz */
    const long double g_world[3] = { 0.0L, 0.0L, 1.0L };
    const long double m_world[3] = { 0.5L, 0.0L, 0.8660254037844386L };

    att_madgwick_storage_t mg_st;
    att_madgwick_config_t mg_cfg = { .sample_period_s = (temsys_real_t)dt, .beta = (temsys_real_t)0.08 };
    att_madgwick_handle_t mg = NULL;
    audit_record(&ctx, att_madgwick_init(&mg_st, &mg_cfg, &mg) == TEMSYS_OK, "mg_init", "init failed");

    att_mahony_storage_t mh_st;
    att_mahony_config_t mh_cfg = { .sample_period_s = (temsys_real_t)dt, .kp = (temsys_real_t)2.0, .ki = (temsys_real_t)0.1 };
    att_mahony_handle_t mh = NULL;
    audit_record(&ctx, att_mahony_init(&mh_st, &mh_cfg, &mh) == TEMSYS_OK, "mh_init", "init failed");

    /* Exact 9-DOF synthetic trajectory (20 seconds = 4,000 steps) + norm drift check */
    long double qt[4] = { 1.0L, 0.0L, 0.0L, 0.0L };
    long double max_norm_err_mg = 0.0L, max_norm_err_mh = 0.0L;
    long double max_deg_mg = 0.0L, max_deg_mh = 0.0L;

    for (int k = 0; k < 4000; ++k) {
        ctx.cases_run++;
        long double t = (long double)k * (long double)dt;
        long double wx = 0.4L * sinl(0.7L * t);
        long double wy = 0.3L * cosl(0.5L * t);
        long double wz = 0.25L * sinl(0.3L * t);

        /* Advance true quaternion via 10 sub-step RK4 */
        long double h = (long double)dt / 10.0L;
        for (int sub = 0; sub < 10; ++sub) {
            long double wq[4] = { 0.0L, wx, wy, wz };
            long double k1[4], k2[4], k3[4], k4[4], tmp[4];
            quat_mul_ld(qt, wq, k1); for (int i = 0; i < 4; ++i) k1[i] *= 0.5L;
            for (int i = 0; i < 4; ++i) tmp[i] = qt[i] + 0.5L * h * k1[i];
            quat_mul_ld(tmp, wq, k2); for (int i = 0; i < 4; ++i) k2[i] *= 0.5L;
            for (int i = 0; i < 4; ++i) tmp[i] = qt[i] + 0.5L * h * k2[i];
            quat_mul_ld(tmp, wq, k3); for (int i = 0; i < 4; ++i) k3[i] *= 0.5L;
            for (int i = 0; i < 4; ++i) tmp[i] = qt[i] + h * k3[i];
            quat_mul_ld(tmp, wq, k4); for (int i = 0; i < 4; ++i) k4[i] *= 0.5L;
            long double n2 = 0.0L;
            for (int i = 0; i < 4; ++i) {
                qt[i] += (h / 6.0L) * (k1[i] + 2.0L * k2[i] + 2.0L * k3[i] + k4[i]);
                n2 += qt[i] * qt[i];
            }
            long double inv = 1.0L / sqrtl(n2);
            for (int i = 0; i < 4; ++i) qt[i] *= inv;
        }

        long double ab[3], mb[3];
        rotate_world_to_body_ld(qt, g_world, ab);
        rotate_world_to_body_ld(qt, m_world, mb);

        audit_record(&ctx, att_madgwick_update_9dof(mg, (temsys_real_t)wx, (temsys_real_t)wy, (temsys_real_t)wz,
                                                    (temsys_real_t)ab[0], (temsys_real_t)ab[1], (temsys_real_t)ab[2],
                                                    (temsys_real_t)mb[0], (temsys_real_t)mb[1], (temsys_real_t)mb[2]) == TEMSYS_OK,
                     "mg_9dof_step", "step failed");
        audit_record(&ctx, att_mahony_update_9dof(mh, (temsys_real_t)wx, (temsys_real_t)wy, (temsys_real_t)wz,
                                                  (temsys_real_t)ab[0], (temsys_real_t)ab[1], (temsys_real_t)ab[2],
                                                  (temsys_real_t)mb[0], (temsys_real_t)mb[1], (temsys_real_t)mb[2]) == TEMSYS_OK,
                     "mh_9dof_step", "step failed");

        att_quat_t qmg, qmh;
        att_madgwick_get_quaternion(mg, &qmg);
        att_mahony_get_quaternion(mh, &qmh);
        long double nmg = fabsl(sqrtl((long double)qmg.q0*qmg.q0 + (long double)qmg.q1*qmg.q1 +
                                      (long double)qmg.q2*qmg.q2 + (long double)qmg.q3*qmg.q3) - 1.0L);
        long double nmh = fabsl(sqrtl((long double)qmh.q0*qmh.q0 + (long double)qmh.q1*qmh.q1 +
                                      (long double)qmh.q2*qmh.q2 + (long double)qmh.q3*qmh.q3) - 1.0L);
        if (nmg > max_norm_err_mg) max_norm_err_mg = nmg;
        if (nmh > max_norm_err_mh) max_norm_err_mh = nmh;
        if (k >= 1000) {
            long double dmg = geodesic_deg(&qmg, qt);
            long double dmh = geodesic_deg(&qmh, qt);
            if (dmg > max_deg_mg) max_deg_mg = dmg;
            if (dmh > max_deg_mh) max_deg_mh = dmh;
        }
    }
    char mmsg[128];
    snprintf(mmsg, sizeof(mmsg), "max geodesic err: madgwick=%.4Lf deg, mahony=%.4Lf deg", max_deg_mg, max_deg_mh);
    audit_record(&ctx, max_norm_err_mg <= AUDIT_TIER_C_NORM, "mg_unit_norm", "Madgwick quaternion norm drifted");
    audit_record(&ctx, max_norm_err_mh <= AUDIT_TIER_C_NORM, "mh_unit_norm", "Mahony quaternion norm drifted");
    /* Allow 1.0 deg for Euler-stepped AHRS discretization at 200 Hz, flag large tracking errors */
    audit_record(&ctx, max_deg_mg < 1.0L, "mg_9dof_tracking", mmsg);
    audit_record(&ctx, max_deg_mh < 1.0L, "mh_9dof_tracking", mmsg);

    /* Edge cases: zero accel, zero mag, collinear acc/mag (magnetic pole), NaN */
    ctx.cases_run++;
    audit_record(&ctx, att_madgwick_update_6dof(mg, 0, 0, 0, 0, 0, 0) == TEMSYS_OK, "mg_zero_acc", "zero acc crashed/failed");
    audit_record(&ctx, att_madgwick_update_9dof(mg, 0, 0, 0, 0, 0, 1, 0, 0, 0) == TEMSYS_OK, "mg_zero_mag", "zero mag failed");
    audit_record(&ctx, att_madgwick_update_9dof(mg, 0, 0, 0, 0, 0, 1, 0, 0, 1) == TEMSYS_OK, "mg_collinear_pole", "collinear pole failed");
    audit_record(&ctx, att_mahony_update_9dof(mh, 0, 0, 0, 0, 0, 1, 0, 0, 1) == TEMSYS_OK, "mh_collinear_pole", "collinear pole failed");
    att_quat_t qcheck;
    att_madgwick_get_quaternion(mg, &qcheck);
    audit_record(&ctx, isfinite((double)qcheck.q0) && isfinite((double)qcheck.q1) &&
                       isfinite((double)qcheck.q2) && isfinite((double)qcheck.q3),
                 "mg_pole_finite", "Madgwick produced NaN on collinear acc||mag");
    att_mahony_get_quaternion(mh, &qcheck);
    audit_record(&ctx, isfinite((double)qcheck.q0) && isfinite((double)qcheck.q1) &&
                       isfinite((double)qcheck.q2) && isfinite((double)qcheck.q3),
                 "mh_pole_finite", "Mahony produced NaN on collinear acc||mag");

    /* NaN immutability */
    att_quat_t q_snap;
    att_madgwick_get_quaternion(mg, &q_snap);
    audit_record(&ctx, att_madgwick_update_6dof(mg, audit_make_qnan(), 0, 0, 0, 0, 1) == TEMSYS_ERR_NON_FINITE,
                 "mg_nan_rejected", "NaN accepted");
    att_madgwick_get_quaternion(mg, &qcheck);
    audit_record(&ctx, memcmp(&q_snap, &qcheck, sizeof(q_snap)) == 0, "mg_nan_immutable", "mutated on NaN");

    /* Left-handed axis remap check (det = -1 reflection should be rejected if proper rotation required) */
    ctx.cases_run++;
    att_madgwick_config_t lh_cfg = ATT_MADGWICK_CONFIG_DEFAULT((temsys_real_t)dt);
    lh_cfg.remap.x_axis.source_axis = ATT_MADGWICK_AXIS_X; lh_cfg.remap.x_axis.sign = -1;
    lh_cfg.remap.y_axis.source_axis = ATT_MADGWICK_AXIS_Y; lh_cfg.remap.y_axis.sign = 1;
    lh_cfg.remap.z_axis.source_axis = ATT_MADGWICK_AXIS_Z; lh_cfg.remap.z_axis.sign = 1;
    att_madgwick_handle_t mg_lh = NULL;
    temsys_status_t st_lh = att_madgwick_init(&mg_st, &lh_cfg, &mg_lh);
    audit_record(&ctx, st_lh == TEMSYS_ERR_INVALID_ARG, "mg_lefthanded_remap_rejected",
                 "att_madgwick accepted left-handed (det=-1) reflection axis remap");

    /* Mahony gyro bias rejection test: constant 0.05 rad/s bias on static sensor */
    ctx.cases_run++;
    att_mahony_init(&mh_st, &mh_cfg, &mh);
    for (int k = 0; k < 8000; ++k) {
        att_mahony_update_6dof(mh, (temsys_real_t)0.05, (temsys_real_t)-0.03, (temsys_real_t)0.0,
                               0, 0, (temsys_real_t)1.0);
    }
    att_euler_t eu;
    att_mahony_get_euler_deg(mh, &eu);
    audit_check_near(&ctx, "mh_bias_reject_roll", (long double)eu.roll, 0.0L, 0.05L, 0.25L);
    audit_check_near(&ctx, "mh_bias_reject_pitch", (long double)eu.pitch, 0.0L, 0.05L, 0.25L);

    audit_ctx_summary(&ctx);
    return ctx.checks_failed;
}

/* ==================== 3. ctrl_pid, ctrl_imc, ctrl_dtc, ctrl_onoff, ctrl_ramp, ctrl_leadlag ==================== */
static uint64_t audit_controllers(void)
{
    audit_ctx_t ctx;
    audit_ctx_init(&ctx, "ctrl_suite");

    /* --- 3A. ctrl_pid: exact recurrence, anti-windup, manual/auto track, stale, safe-state --- */
    ctrl_pid_storage_t pid_st;
    temsys_real_t pid_buf[CTRL_PID_BUFFER_SIZE(1)];
    ctrl_pid_config_t pcfg = CTRL_PID_CONFIG_DEFAULT(1, (temsys_real_t)0.01, (temsys_real_t)2.0,
                                                     (temsys_real_t)5.0, (temsys_real_t)0.1, pid_buf);
    pcfg.out_min = (temsys_real_t)-10.0;
    pcfg.out_max = (temsys_real_t)10.0;
    pcfg.safe_output = (temsys_real_t)-1.0;
    pcfg.stale_sample_limit = 5u;
    pcfg.stale_sample_epsilon = (temsys_real_t)1e-5;
    ctrl_pid_handle_t pid = NULL;
    ctx.cases_run++;
    audit_record(&ctx, ctrl_pid_init(&pid_st, &pcfg, &pid) == TEMSYS_OK, "pid_init", "init failed");

    /* Anti-windup check: drive huge error +100 for 200 steps, verify integral stays bounded */
    temsys_real_t u = 0;
    for (int k = 0; k < 200; ++k) {
        temsys_real_t meas = (temsys_real_t)(0.001 * k); /* changing so stale does not trip */
        ctrl_pid_process_scalar(pid, (temsys_real_t)100.0, meas, 0, NULL, &u);
    }
    temsys_real_t integ = 0;
    ctrl_pid_get_integral(pid, 0, &integ);
    audit_record(&ctx, fabsl((long double)integ) < 10.0L && u == (temsys_real_t)10.0,
                 "pid_antiwindup_bounded", "integral wound up during output saturation");

    /* Bumpless manual -> auto transfer */
    ctx.cases_run++;
    ctrl_pid_reset(pid);
    ctrl_pid_set_mode(pid, CTRL_PID_MODE_MANUAL);
    temsys_real_t man_u = (temsys_real_t)4.5, sp = (temsys_real_t)10.0, y_m = (temsys_real_t)8.0;
    audit_record(&ctx, ctrl_pid_track_output(pid, &man_u, &sp, &y_m) == TEMSYS_OK, "pid_track", "track failed");
    ctrl_pid_set_mode(pid, CTRL_PID_MODE_AUTO);
    ctrl_pid_process_scalar(pid, sp, y_m, 0, NULL, &u);
    audit_check_near(&ctx, "pid_bumpless_transfer", (long double)u, 4.5L, 1e-4L, 1e-4L);

    /* Safe state latch & NaN immutability */
    ctx.cases_run++;
    ctrl_pid_enter_safe_state(pid);
    ctrl_pid_process_scalar(pid, sp, y_m, 0, NULL, &u);
    audit_check_near(&ctx, "pid_safe_output", (long double)u, -1.0L, AUDIT_TIER_A_REL, AUDIT_TIER_A_ABS_ZERO);
    ctrl_pid_clear_safe_state(pid);
    audit_record(&ctx, ctrl_pid_process_scalar(pid, audit_make_qnan(), y_m, 0, NULL, &u) == TEMSYS_ERR_NON_FINITE,
                 "pid_nan_rejected", "NaN accepted");

    /* --- 3B. ctrl_imc: 1st-order & 2nd-order Tustin oracle --- */
    ctrl_imc_storage_t imc_st;
    temsys_real_t imc_buf[CTRL_IMC_BUFFER_SIZE(1)];
    ctrl_imc_config_t icfg = CTRL_IMC_CONFIG_DEFAULT(1, (temsys_real_t)0.01, (temsys_real_t)2.0,
                                                     (temsys_real_t)0.5, (temsys_real_t)0.2, imc_buf);
    ctrl_imc_handle_t imc = NULL;
    ctx.cases_run++;
    audit_record(&ctx, ctrl_imc_init(&imc_st, &icfg, &imc) == TEMSYS_OK, "imc_1st_init", "init failed");
    long double dt_l = 0.01L, kp_l = 2.0L, tp_l = 0.5L, tc_l = 0.2L;
    long double k1 = dt_l / (2.0L * tc_l * kp_l) + tp_l / (tc_l * kp_l);
    long double k2 = dt_l / (2.0L * tc_l * kp_l) - tp_l / (tc_l * kp_l);
    long double u_ref = 0.0L, e_prev = 0.0L;
    for (int k = 0; k < 200; ++k) {
        temsys_real_t r = (temsys_real_t)1.0;
        temsys_real_t y = (temsys_real_t)(0.3 * sin(0.05 * k));
        audit_record(&ctx, ctrl_imc_process_scalar(imc, r, y, &u) == TEMSYS_OK, "imc_step", "step failed");
        long double e = (long double)r - (long double)y;
        u_ref = u_ref + k1 * e + k2 * e_prev;
        e_prev = e;
        audit_check_near(&ctx, "imc_1st_oracle", (long double)u, u_ref,
                         AUDIT_TIER_A_REL * 20.0L, AUDIT_TIER_A_ABS_ZERO * 50.0L);
    }

    /* --- 3C. ctrl_dtc: Smith predictor steady-state & delay line --- */
    ctrl_dtc_storage_t dtc_st;
    temsys_real_t dtc_buf[CTRL_DTC_BUFFER_SIZE(20)];
    ctrl_dtc_config_t dcfg = {
        .model = CTRL_DTC_MODEL_FIRST_ORDER,
        .sample_period_s = (temsys_real_t)0.01,
        .plant_gain = (temsys_real_t)2.0,
        .plant_time_constant_s = (temsys_real_t)0.5,
        .delay_steps = 20u,
        .mismatch_filter_tau_s = (temsys_real_t)0.0,
        .delay_buffer = dtc_buf
    };
    ctrl_dtc_handle_t dtc = NULL;
    ctx.cases_run++;
    audit_record(&ctx, ctrl_dtc_init(&dtc_st, &dcfg, &dtc) == TEMSYS_OK, "dtc_init", "init failed");
    temsys_real_t y_comp = 0, y_mod = 0;
    for (int k = 0; k < 500; ++k) {
        ctrl_dtc_compensate(dtc, (temsys_real_t)0.0, &y_comp);
        ctrl_dtc_update_control(dtc, (temsys_real_t)1.0);
    }
    ctrl_dtc_get_model_output(dtc, &y_mod);
    audit_check_near(&ctx, "dtc_model_dc_gain", (long double)y_mod, 2.0L, 1e-3L, 1e-3L);

    /* --- 3D. ctrl_onoff: hysteresis + min_on/min_off dwell enforcement --- */
    ctrl_onoff_storage_t oo_st;
    temsys_real_t oo_buf[CTRL_ONOFF_BUFFER_SIZE(1)];
    ctrl_onoff_config_t ocfg = {
        .dim = 1, .sample_period_s = (temsys_real_t)0.1, .hysteresis = (temsys_real_t)2.0,
        .on_output = (temsys_real_t)1.0, .off_output = (temsys_real_t)0.0,
        .safe_output = (temsys_real_t)0.0, .min_on_time_s = (temsys_real_t)0.5,
        .min_off_time_s = (temsys_real_t)0.5, .invert = false, .memory_buffer = oo_buf
    };
    ctrl_onoff_handle_t oo = NULL;
    ctx.cases_run++;
    audit_record(&ctx, ctrl_onoff_init(&oo_st, &ocfg, &oo) == TEMSYS_OK, "onoff_init", "init failed");
    /* Turn ON (y = 0 < sp - 1 = 9), then immediately push y = 20 (> sp + 1 = 11) and verify min_on_time holds ON */
    ctrl_onoff_process_scalar(oo, (temsys_real_t)10.0, (temsys_real_t)0.0, &u);
    audit_check_near(&ctx, "onoff_turns_on", (long double)u, 1.0L, 1e-6L, 1e-6L);
    bool held_during_dwell = true;
    for (int k = 0; k < 4; ++k) {
        ctrl_onoff_process_scalar(oo, (temsys_real_t)10.0, (temsys_real_t)20.0, &u);
        if (u != (temsys_real_t)1.0) held_during_dwell = false;
    }
    audit_record(&ctx, held_during_dwell, "onoff_min_on_dwell", "switched off before min_on_time_s elapsed");
    ctrl_onoff_process_scalar(oo, (temsys_real_t)10.0, (temsys_real_t)20.0, &u);
    ctrl_onoff_process_scalar(oo, (temsys_real_t)10.0, (temsys_real_t)20.0, &u);
    audit_check_near(&ctx, "onoff_turns_off_after_dwell", (long double)u, 0.0L, 1e-6L, 1e-6L);

    /* --- 3E. ctrl_ramp: linear & trapezoidal stopping overshoot check --- */
    ctrl_ramp_storage_t rmp_st;
    temsys_real_t rmp_buf[CTRL_RAMP_BUFFER_SIZE(1)];
    ctrl_ramp_config_t rcfg = {
        .dim = 1, .sample_period_s = (temsys_real_t)0.01,
        .max_rise_rate_per_s = (temsys_real_t)5.0,
        .max_fall_rate_per_s = (temsys_real_t)2.0,
        .max_accel_per_s2 = (temsys_real_t)10.0,
        .memory_buffer = rmp_buf
    };
    ctrl_ramp_handle_t rmp = NULL;
    ctx.cases_run++;
    audit_record(&ctx, ctrl_ramp_init(&rmp_st, &rcfg, &rmp) == TEMSYS_OK, "ramp_trap_init", "init failed");
    temsys_real_t r_out = 0, r_prev = 0, r_max = 0;
    bool rate_ok = true;
    for (int k = 0; k < 500; ++k) {
        ctrl_ramp_process_scalar(rmp, (temsys_real_t)10.0, &r_out);
        if (r_out > r_max) r_max = r_out;
        temsys_real_t rate = (r_out - r_prev) / (temsys_real_t)0.01;
        if (rate > (temsys_real_t)5.05) rate_ok = false;
        r_prev = r_out;
    }
    char rmsg[128];
    snprintf(rmsg, sizeof(rmsg), "trapezoidal ramp peak=%.6f target=10.000000 final=%.6f", (double)r_max, (double)r_out);
    audit_record(&ctx, rate_ok, "ramp_rate_limit", "exceeded max_rise_rate_per_s");
    audit_record(&ctx, r_max <= (temsys_real_t)10.001, "ramp_trap_no_overshoot", rmsg);
    audit_check_near(&ctx, "ramp_trap_converged", (long double)r_out, 10.0L, 1e-4L, 1e-4L);

    /* Trapezoidal ramp sudden target reversal (moving at full velocity +5/s, target drops from 10 to 0) */
    ctx.cases_run++;
    ctrl_ramp_reset(rmp);
    for (int k = 0; k < 80; ++k) ctrl_ramp_process_scalar(rmp, (temsys_real_t)10.0, &r_out);
    temsys_real_t rev_min = r_out;
    for (int k = 0; k < 600; ++k) {
        ctrl_ramp_process_scalar(rmp, (temsys_real_t)0.0, &r_out);
        if (r_out < rev_min) rev_min = r_out;
    }
    snprintf(rmsg, sizeof(rmsg), "reversal min=%.6f target=0.0 final=%.6f", (double)rev_min, (double)r_out);
    audit_record(&ctx, rev_min >= (temsys_real_t)-0.01, "ramp_reversal_no_undershoot", rmsg);
    audit_check_near(&ctx, "ramp_reversal_converged", (long double)r_out, 0.0L, 1e-4L, 1e-4L);

    /* --- 3F. ctrl_leadlag: Tustin oracle --- */
    ctrl_leadlag_storage_t ll_st;
    temsys_real_t ll_buf[CTRL_LEADLAG_BUFFER_SIZE(1)];
    ctrl_leadlag_config_t lcfg = {
        .dim = 1, .sample_period_s = (temsys_real_t)0.01, .gain = (temsys_real_t)1.5,
        .tau_zero_s = (temsys_real_t)0.2, .tau_pole_s = (temsys_real_t)0.05,
        .memory_buffer = ll_buf
    };
    ctrl_leadlag_handle_t ll = NULL;
    ctx.cases_run++;
    audit_record(&ctx, ctrl_leadlag_init(&ll_st, &lcfg, &ll) == TEMSYS_OK, "leadlag_init", "init failed");
    long double tz = 0.2L, tp = 0.05L, g = 1.5L, d = 0.01L;
    long double a0 = 2.0L * tp + d;
    long double b0 = g * (2.0L * tz + d) / a0;
    long double b1 = g * (d - 2.0L * tz) / a0;
    long double a1 = (d - 2.0L * tp) / a0;
    long double x_p = 0.0L, y_p = 0.0L;
    for (int k = 0; k < 200; ++k) {
        temsys_real_t x = (temsys_real_t)1.0;
        temsys_real_t y = 0;
        ctrl_leadlag_process_scalar(ll, x, &y);
        long double y_o = b0 * (long double)x + b1 * x_p - a1 * y_p;
        x_p = (long double)x; y_p = y_o;
        audit_check_near(&ctx, "leadlag_tustin_oracle", (long double)y, y_o,
                         AUDIT_TIER_A_REL * 20.0L, AUDIT_TIER_A_ABS_ZERO * 50.0L);
    }

    audit_ctx_summary(&ctx);
    return ctx.checks_failed;
}

/* ==================== 4. Independent RK4 SIL Closed-Loop Plants & ctrl_autotune ==================== */
static uint64_t audit_sil_and_autotune(void)
{
    audit_ctx_t ctx;
    audit_ctx_init(&ctx, "sil_and_autotune");

    const double dt = 0.01;

    /* --- 4A. Independent RK4 FOPDT plant (K=2.5, tau=1.2s, theta=0.20s = 20 samples) --- */
    /* Test ctrl_autotune STEP_FOPDT + RELAY identification + closed-loop PID & IMC+DTC */
    {
        ctx.cases_run++;
        ctrl_autotune_storage_t at_st;
        ctrl_autotune_config_t acfg;
        memset(&acfg, 0, sizeof(acfg));
        acfg.method = CTRL_AUTOTUNE_METHOD_STEP_FOPDT;
        acfg.rule = CTRL_AUTOTUNE_RULE_IMC_LAMBDA;
        acfg.sample_period_s = (temsys_real_t)dt;
        acfg.bias_output = (temsys_real_t)0.0;
        acfg.output_step = (temsys_real_t)1.0;
        acfg.timeout_s = (temsys_real_t)25.0;
        ctrl_autotune_handle_t at = NULL;
        audit_record(&ctx, ctrl_autotune_init(&at_st, &acfg, &at) == TEMSYS_OK, "autotune_step_init", "init failed");
        audit_record(&ctx, ctrl_autotune_start(at) == TEMSYS_OK, "autotune_step_start", "start failed");

        /* Independent continuous RK4 FOPDT plant: tau * dy/dt + y = K * u(t - theta) */
        double y_p = 0.0;
        double dline[20] = { 0 };
        size_t dhead = 0;
        ctrl_autotune_state_t st_at = CTRL_AUTOTUNE_STATE_IDLE;
        for (int k = 0; k < 2500; ++k) {
            temsys_real_t u_cmd = 0;
            ctrl_autotune_step(at, (temsys_real_t)y_p, &u_cmd, &st_at);
            double u_del = dline[dhead];
            dline[dhead] = (double)u_cmd;
            dhead = (dhead + 1u) % 20u;
            double h = dt / 10.0;
            for (int s = 0; s < 10; ++s) {
                double k1 = (2.5 * u_del - y_p) / 1.2;
                double k2 = (2.5 * u_del - (y_p + 0.5 * h * k1)) / 1.2;
                double k3 = (2.5 * u_del - (y_p + 0.5 * h * k2)) / 1.2;
                double k4 = (2.5 * u_del - (y_p + h * k3)) / 1.2;
                y_p += (h / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
            }
            if (st_at == CTRL_AUTOTUNE_STATE_DONE) break;
        }
        audit_record(&ctx, st_at == CTRL_AUTOTUNE_STATE_DONE, "autotune_step_converged", "did not reach DONE");
        ctrl_autotune_result_t res;
        ctrl_autotune_get_result(at, &res);
        audit_record(&ctx, res.valid, "autotune_step_valid", "result not valid");
        audit_check_near(&ctx, "autotune_fopdt_K", (long double)res.plant_gain, 2.5L, 0.05L, 0.05L);
        audit_check_near(&ctx, "autotune_fopdt_tau", (long double)res.plant_time_constant_s, 1.2L, 0.10L, 0.10L);
        audit_check_near(&ctx, "autotune_fopdt_theta", (long double)res.dead_time_s, 0.20L, 0.25L, 0.05L);

        /* Now close the loop on the SAME FOPDT plant using ctrl_imc + ctrl_dtc with identified model */
        ctrl_imc_storage_t imc_st;
        temsys_real_t imc_buf[CTRL_IMC_BUFFER_SIZE(1)];
        ctrl_imc_config_t icfg = CTRL_IMC_CONFIG_DEFAULT(1, (temsys_real_t)dt, res.plant_gain,
                                                         res.plant_time_constant_s, res.control_time_constant_s, imc_buf);
        icfg.out_min = (temsys_real_t)-5.0; icfg.out_max = (temsys_real_t)5.0;
        ctrl_imc_handle_t imc = NULL;
        ctrl_imc_init(&imc_st, &icfg, &imc);

        ctrl_dtc_storage_t dtc_st;
        temsys_real_t dtc_buf[CTRL_DTC_BUFFER_SIZE(32)];
        ctrl_dtc_config_t dcfg = {
            .model = CTRL_DTC_MODEL_FIRST_ORDER, .sample_period_s = (temsys_real_t)dt,
            .plant_gain = res.plant_gain, .plant_time_constant_s = res.plant_time_constant_s,
            .delay_steps = res.delay_steps, .mismatch_filter_tau_s = (temsys_real_t)0.05,
            .delay_buffer = dtc_buf
        };
        ctrl_dtc_handle_t dtc = NULL;
        ctrl_dtc_init(&dtc_st, &dcfg, &dtc);

        y_p = 0.0; memset(dline, 0, sizeof(dline)); dhead = 0;
        double y_peak = 0.0;
        for (int k = 0; k < 1500; ++k) {
            temsys_real_t y_comp = 0, u_cmd = 0;
            ctrl_dtc_compensate(dtc, (temsys_real_t)y_p, &y_comp);
            ctrl_imc_process_scalar(imc, (temsys_real_t)1.0, y_comp, &u_cmd);
            ctrl_dtc_update_control(dtc, u_cmd);
            double u_del = dline[dhead]; dline[dhead] = (double)u_cmd; dhead = (dhead + 1u) % 20u;
            double h = dt / 10.0;
            for (int s = 0; s < 10; ++s) {
                double k1 = (2.5 * u_del - y_p) / 1.2;
                double k2 = (2.5 * u_del - (y_p + 0.5 * h * k1)) / 1.2;
                double k3 = (2.5 * u_del - (y_p + 0.5 * h * k2)) / 1.2;
                double k4 = (2.5 * u_del - (y_p + h * k3)) / 1.2;
                y_p += (h / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
            }
            if (y_p > y_peak) y_peak = y_p;
        }
        audit_check_near(&ctx, "sil_fopdt_imc_dtc_ss", (long double)y_p, 1.0L, 0.02L, 0.02L);
        audit_record(&ctx, y_peak < 1.25, "sil_fopdt_imc_dtc_overshoot", "excessive overshoot on FOPDT");
    }

    /* --- 4B. ctrl_autotune RELAY on FOPDT plant + closed-loop PID verification --- */
    {
        ctx.cases_run++;
        ctrl_autotune_storage_t at_st;
        ctrl_autotune_config_t acfg;
        memset(&acfg, 0, sizeof(acfg));
        acfg.method = CTRL_AUTOTUNE_METHOD_RELAY;
        acfg.rule = CTRL_AUTOTUNE_RULE_TYREUS_LUYBEN;
        acfg.sample_period_s = (temsys_real_t)dt;
        acfg.setpoint = (temsys_real_t)1.0;
        acfg.bias_output = (temsys_real_t)0.4;
        acfg.output_step = (temsys_real_t)0.5;
        acfg.hysteresis = (temsys_real_t)0.02;
        acfg.timeout_s = (temsys_real_t)30.0;
        ctrl_autotune_handle_t at = NULL;
        ctrl_autotune_init(&at_st, &acfg, &at);
        ctrl_autotune_start(at);

        double y_p = 1.0, dline[20];
        for (int i = 0; i < 20; ++i) dline[i] = 0.4;
        size_t dhead = 0;
        ctrl_autotune_state_t st_at = CTRL_AUTOTUNE_STATE_IDLE;
        for (int k = 0; k < 3000; ++k) {
            temsys_real_t u_cmd = 0;
            ctrl_autotune_step(at, (temsys_real_t)y_p, &u_cmd, &st_at);
            double u_del = dline[dhead]; dline[dhead] = (double)u_cmd; dhead = (dhead + 1u) % 20u;
            double h = dt / 10.0;
            for (int s = 0; s < 10; ++s) {
                double k1 = (2.5 * u_del - y_p) / 1.2;
                double k2 = (2.5 * u_del - (y_p + 0.5 * h * k1)) / 1.2;
                double k3 = (2.5 * u_del - (y_p + 0.5 * h * k2)) / 1.2;
                double k4 = (2.5 * u_del - (y_p + h * k3)) / 1.2;
                y_p += (h / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
            }
            if (st_at == CTRL_AUTOTUNE_STATE_DONE) break;
        }
        audit_record(&ctx, st_at == CTRL_AUTOTUNE_STATE_DONE, "autotune_relay_done", "relay did not converge");
        ctrl_autotune_result_t res;
        ctrl_autotune_get_result(at, &res);
        audit_record(&ctx, res.valid && res.kp > 0 && res.ki > 0, "autotune_relay_valid_gains", "invalid relay gains");

        /* Test emitted PID gains on the FOPDT plant */
        ctrl_pid_storage_t pid_st;
        temsys_real_t pid_buf[CTRL_PID_BUFFER_SIZE(1)];
        ctrl_pid_config_t pcfg = CTRL_PID_CONFIG_DEFAULT(1, (temsys_real_t)dt, res.kp, res.ki, res.kd, pid_buf);
        pcfg.out_min = (temsys_real_t)-5.0; pcfg.out_max = (temsys_real_t)5.0;
        ctrl_pid_handle_t pid = NULL;
        ctrl_pid_init(&pid_st, &pcfg, &pid);
        y_p = 0.0; memset(dline, 0, sizeof(dline)); dhead = 0;
        for (int k = 0; k < 2000; ++k) {
            temsys_real_t u_cmd = 0;
            ctrl_pid_process_scalar(pid, (temsys_real_t)1.0, (temsys_real_t)y_p, 0, NULL, &u_cmd);
            double u_del = dline[dhead]; dline[dhead] = (double)u_cmd; dhead = (dhead + 1u) % 20u;
            double h = dt / 10.0;
            for (int s = 0; s < 10; ++s) {
                double k1 = (2.5 * u_del - y_p) / 1.2;
                double k2 = (2.5 * u_del - (y_p + 0.5 * h * k1)) / 1.2;
                double k3 = (2.5 * u_del - (y_p + 0.5 * h * k2)) / 1.2;
                double k4 = (2.5 * u_del - (y_p + h * k3)) / 1.2;
                y_p += (h / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
            }
        }
        audit_check_near(&ctx, "sil_relay_pid_ss", (long double)y_p, 1.0L, 0.03L, 0.03L);
    }

    /* --- 4C. SIL Underdamped 2nd-order resonant plant (wn=10, zeta=0.15) with ctrl_imc 2nd-order --- */
    {
        ctx.cases_run++;
        ctrl_imc_storage_t imc_st;
        temsys_real_t imc_buf[CTRL_IMC_BUFFER_SIZE(1)];
        ctrl_imc_config_t icfg;
        memset(&icfg, 0, sizeof(icfg));
        icfg.dim = 1;
        icfg.order = CTRL_IMC_ORDER_SECOND;
        icfg.sample_period_s = (temsys_real_t)dt;
        icfg.plant_gain = (temsys_real_t)1.0;
        icfg.plant_natural_freq_rad_s = (temsys_real_t)10.0;
        icfg.plant_damping_ratio = (temsys_real_t)0.15;
        icfg.control_time_constant_s = (temsys_real_t)0.25;
        icfg.out_min = (temsys_real_t)-10.0; icfg.out_max = (temsys_real_t)10.0;
        icfg.memory_buffer = imc_buf;
        ctrl_imc_handle_t imc = NULL;
        audit_record(&ctx, ctrl_imc_init(&imc_st, &icfg, &imc) == TEMSYS_OK, "imc_2nd_init", "init failed");

        double y = 0.0, yd = 0.0, y_peak = 0.0;
        for (int k = 0; k < 1000; ++k) {
            temsys_real_t u_cmd = 0;
            ctrl_imc_process_scalar(imc, (temsys_real_t)1.0, (temsys_real_t)y, &u_cmd);
            double h = dt / 10.0;
            for (int s = 0; s < 10; ++s) {
                double a1 = 100.0 * ((double)u_cmd - y) - 3.0 * yd;
                double y2 = y + 0.5 * h * yd, yd2 = yd + 0.5 * h * a1;
                double a2 = 100.0 * ((double)u_cmd - y2) - 3.0 * yd2;
                double y3 = y + 0.5 * h * yd2, yd3 = yd + 0.5 * h * a2;
                double a3 = 100.0 * ((double)u_cmd - y3) - 3.0 * yd3;
                double y4 = y + h * yd3, yd4 = yd + h * a3;
                double a4 = 100.0 * ((double)u_cmd - y4) - 3.0 * yd4;
                y += (h / 6.0) * (yd + 2.0 * yd2 + 2.0 * yd3 + yd4);
                yd += (h / 6.0) * (a1 + 2.0 * a2 + 2.0 * a3 + a4);
            }
            if (y > y_peak) y_peak = y;
        }
        audit_check_near(&ctx, "sil_resonant_imc2_ss", (long double)y, 1.0L, 0.02L, 0.02L);
        audit_record(&ctx, y_peak < 1.15, "sil_resonant_imc2_damped", "resonant plant not damped by 2nd-order IMC");
    }

    /* --- 4D. SIL Unstable Nonlinear Inverted Pendulum (theta'' = 9.81*sin(theta) + u) --- */
    {
        ctx.cases_run++;
        ctrl_pid_storage_t pid_st;
        temsys_real_t pid_buf[CTRL_PID_BUFFER_SIZE(1)];
        ctrl_pid_config_t pcfg = CTRL_PID_CONFIG_DEFAULT(1, (temsys_real_t)0.005, (temsys_real_t)30.0,
                                                         (temsys_real_t)5.0, (temsys_real_t)8.0, pid_buf);
        pcfg.out_min = (temsys_real_t)-25.0; pcfg.out_max = (temsys_real_t)25.0;
        ctrl_pid_handle_t pid = NULL;
        ctrl_pid_init(&pid_st, &pcfg, &pid);

        double th = 0.25, thd = 0.0;
        const double pdt = 0.005;
        for (int k = 0; k < 3000; ++k) {
            temsys_real_t u_cmd = 0;
            temsys_real_t obs_d = (temsys_real_t)thd;
            ctrl_pid_process_scalar(pid, (temsys_real_t)0.0, (temsys_real_t)th, 0, &obs_d, &u_cmd);
            double h = pdt / 10.0;
            for (int s = 0; s < 10; ++s) {
                double a1 = 9.81 * sin(th) + (double)u_cmd;
                double t2 = th + 0.5 * h * thd, d2 = thd + 0.5 * h * a1;
                double a2 = 9.81 * sin(t2) + (double)u_cmd;
                double t3 = th + 0.5 * h * d2, d3 = thd + 0.5 * h * a2;
                double a3 = 9.81 * sin(t3) + (double)u_cmd;
                double t4 = th + h * d3, d4 = thd + h * a3;
                double a4 = 9.81 * sin(t4) + (double)u_cmd;
                th += (h / 6.0) * (thd + 2.0 * d2 + 2.0 * d3 + d4);
                thd += (h / 6.0) * (a1 + 2.0 * a2 + 2.0 * a3 + a4);
            }
        }
        audit_check_near(&ctx, "sil_inverted_pendulum_stabilized", (long double)th, 0.0L, 1e-3L, 1e-3L);
    }

    audit_ctx_summary(&ctx);
    return ctx.checks_failed;
}

/* ==================== 5. sim_* (sim_rls, sim_plant, sim_sensor, sim_metrics, sim_signal) ==================== */
static uint64_t audit_sim_modules(void)
{
    audit_ctx_t ctx;
    audit_ctx_init(&ctx, "sim_modules");
    audit_rng_t rng = { 0x51A001ULL };

    /* sim_rls: 2-parameter identification y = 2.5*u1 - 1.3*u2 + covariance windup stress */
    ctx.cases_run++;
    sim_rls_t rls;
    audit_record(&ctx, sim_rls_init(&rls, 2u, (temsys_real_t)0.99, (temsys_real_t)100.0) == TEMSYS_OK,
                 "rls_init", "init failed");
    for (int k = 0; k < 400; ++k) {
        temsys_real_t phi[2] = { (temsys_real_t)audit_rng_uniform(&rng, -2.0, 2.0),
                                 (temsys_real_t)audit_rng_uniform(&rng, -2.0, 2.0) };
        temsys_real_t y = (temsys_real_t)(2.5 * (double)phi[0] - 1.3 * (double)phi[1]);
        audit_record(&ctx, sim_rls_update(&rls, phi, y) == TEMSYS_OK, "rls_upd", "update failed");
    }
    temsys_real_t theta[2] = { 0 };
    sim_rls_get_params(&rls, theta);
    audit_check_near(&ctx, "rls_theta0", (long double)theta[0], 2.5L, 1e-3L, 1e-3L);
    audit_check_near(&ctx, "rls_theta1", (long double)theta[1], -1.3L, 1e-3L, 1e-3L);

    /* RLS zero-excitation covariance windup check (lambda = 0.9, phi = [0, 0] for 5000 steps) */
    ctx.cases_run++;
    sim_rls_init(&rls, 2u, (temsys_real_t)0.9, (temsys_real_t)100.0);
    temsys_real_t zero_phi[2] = { 0, 0 };
    for (int k = 0; k < 5000; ++k) {
        sim_rls_update(&rls, zero_phi, (temsys_real_t)0.0);
    }
    audit_record(&ctx, isfinite((double)rls.p[0][0]) && isfinite((double)rls.p[1][1]),
                 "rls_cov_windup_bounded", "sim_rls covariance overflowed to Inf under zero excitation");

    /* sim_plant FOPDT ZOH exact analytical match */
    ctx.cases_run++;
    sim_plant_storage_t pst;
    sim_plant_config_t pcfg = SIM_PLANT_DEFAULT_FOPDT((temsys_real_t)0.01, (temsys_real_t)2.0,
                                                      (temsys_real_t)0.5, 0u, NULL);
    sim_plant_handle_t ph = NULL;
    audit_record(&ctx, sim_plant_init(&pst, &pcfg, &ph) == TEMSYS_OK, "sim_plant_init", "init failed");
    temsys_real_t y = 0;
    for (int k = 1; k <= 200; ++k) {
        sim_plant_step(ph, (temsys_real_t)1.0, &y);
        long double exact = 2.0L * (1.0L - expl(-((long double)k * 0.01L) / 0.5L));
        audit_check_near(&ctx, "sim_plant_zoh_exact", (long double)y, exact,
                         AUDIT_TIER_A_REL * 20.0L, AUDIT_TIER_A_ABS_ZERO * 50.0L);
    }

    /* sim_sensor deterministic seed repeatability */
    ctx.cases_run++;
    sim_sensor_storage_t sst1, sst2;
    sim_sensor_config_t scfg = SIM_SENSOR_DEFAULT((temsys_real_t)0.01, 42u);
    scfg.noise_std = (temsys_real_t)0.2;
    scfg.quantization_step = (temsys_real_t)0.05;
    sim_sensor_handle_t sh1 = NULL, sh2 = NULL;
    sim_sensor_init(&sst1, &scfg, &sh1);
    sim_sensor_init(&sst2, &scfg, &sh2);
    bool identical = true;
    for (int k = 0; k < 200; ++k) {
        temsys_real_t m1 = 0, m2 = 0;
        sim_sensor_apply(sh1, (temsys_real_t)1.0, &m1);
        sim_sensor_apply(sh2, (temsys_real_t)1.0, &m2);
        if (m1 != m2) identical = false;
    }
    audit_record(&ctx, identical, "sim_sensor_deterministic_seed", "different outputs for identical seed");

    /* sim_metrics exact IAE and control TV */
    ctx.cases_run++;
    sim_metrics_storage_t mst;
    sim_metrics_config_t mcfg = SIM_METRICS_DEFAULT((temsys_real_t)0.1, (temsys_real_t)1.0);
    sim_metrics_handle_t mh = NULL;
    sim_metrics_init(&mst, &mcfg, &mh);
    for (int k = 0; k < 10; ++k) {
        sim_metrics_update(mh, (temsys_real_t)1.0, (temsys_real_t)0.5, (temsys_real_t)0.5,
                           (temsys_real_t)0.5, (temsys_real_t)(k % 2));
    }
    sim_metrics_report_t rep;
    sim_metrics_get_report(mh, &rep);
    /* IAE = 10 * |1.0 - 0.5| * 0.1 = 0.5; control_tv = 9 transitions of 1.0 = 9.0 */
    audit_check_near(&ctx, "sim_metrics_iae", (long double)rep.iae, 0.5L, 1e-4L, 1e-4L);
    audit_check_near(&ctx, "sim_metrics_tv", (long double)rep.control_tv, 9.0L, 1e-4L, 1e-4L);

    audit_ctx_summary(&ctx);
    return ctx.checks_failed;
}

int main(void)
{
    uint64_t total_fail = 0;
    audit_heap_trap_arm();
    total_fail += audit_obs_kalman();
    total_fail += audit_obs_ekf();
    total_fail += audit_att_estimators();
    total_fail += audit_controllers();
    total_fail += audit_sil_and_autotune();
    total_fail += audit_sim_modules();
    audit_heap_trap_disarm();

    if (audit_heap_trap_count() != 0ULL) {
        fprintf(stdout, "[FAIL] stage3 heap trap violations: %llu\n", (unsigned long long)audit_heap_trap_count());
        total_fail++;
    }
    return (total_fail == 0ULL) ? 0 : 1;
}
