#define _POSIX_C_SOURCE 200809L

#include "audit_common.h"
#include "att_madgwick.h"
#include "att_math.h"
#include "ctrl_pid.h"
#include "flt_biquad.h"
#include "obs_kalman.h"
#include "sig_utils.h"
#include "temsys_port.h"

#include <signal.h>
#include <sys/wait.h>
#include <unistd.h>

/* Run `fn(arg)` in a forked child with a hard 1 s wall-clock alarm to detect infinite loops. */
static bool run_bounded_child(void (*fn)(void *), void *arg, int *out_sig)
{
    fflush(stdout);
    fflush(stderr);
    pid_t pid = fork();
    if (pid < 0) {
        return false;
    }
    if (pid == 0) {
        alarm(1u);
        fn(arg);
        _exit(0);
    }
    int status = 0;
    if (waitpid(pid, &status, 0) < 0) {
        return false;
    }
    if (WIFSIGNALED(status)) {
        if (out_sig != NULL) {
            *out_sig = WTERMSIG(status);
        }
        return false;
    }
    if (out_sig != NULL) {
        *out_sig = 0;
    }
    return WIFEXITED(status) && WEXITSTATUS(status) == 0;
}

static void call_wrap_pi_arg(void *p)
{
    temsys_real_t val = *(const temsys_real_t *)p;
    volatile temsys_real_t out = sig_utils_wrap_pi(val);
    (void)out;
}

static void test_core_types_and_macros(audit_ctx_t *ctx)
{
    /* TEMSYS_CLAMP NaN and inverted-bound edge cases */
    ctx->cases_run++;
    temsys_real_t nan_res = TEMSYS_CLAMP(audit_make_qnan(), (temsys_real_t)-1.0, (temsys_real_t)1.0);
    audit_record(ctx, isnan((double)nan_res), "clamp_nan_propagates", "expected NaN propagation check");

    /* Side-effect check: macro evaluates argument more than once */
    ctx->cases_run++;
    int eval_count = 0;
    temsys_real_t base = (temsys_real_t)0.5;
    temsys_real_t r = TEMSYS_CLAMP((eval_count++, base), (temsys_real_t)0.0, (temsys_real_t)1.0);
    (void)r;
    audit_record(ctx, eval_count == 1, "TEMSYS_CLAMP_single_eval",
                 "macro evaluated x multiple times (side-effect hazard)");

    /* Port hooks default contract */
    ctx->cases_run++;
    temsys_port_notify_fault("audit", TEMSYS_FAULT_NONE);
    audit_record(ctx, temsys_port_timestamp_us() == 0ULL, "port_timestamp_default", "expected 0");
}

static void test_core_att_math(audit_ctx_t *ctx)
{
    audit_rng_t rng = { 0x123456789ABCDEF0ULL };

    /* Null safety */
    ctx->cases_run++;
    audit_record(ctx, !att_math_quat_normalize(NULL), "quat_norm_null", "NULL accepted");
    att_math_quat_to_euler_rad(NULL, NULL);
    att_math_quat_to_euler_deg(NULL, NULL);
    att_math_euler_rad_to_quat(NULL, NULL);
    att_math_quat_to_rotmat(NULL, NULL);

    /* Normalization boundary cases */
    const temsys_real_t scales[] = {
        (temsys_real_t)0.0,
        (temsys_real_t)1e-7,
        (temsys_real_t)1e-5,
        (temsys_real_t)1.0,
        (temsys_real_t)1e6,
        (temsys_real_t)1e20,
        audit_make_qnan(),
        audit_make_inf(false),
    };
    for (size_t i = 0; i < sizeof(scales) / sizeof(scales[0]); ++i) {
        ctx->cases_run++;
        att_quat_t q = { scales[i], (temsys_real_t)0.0, (temsys_real_t)0.0, (temsys_real_t)0.0 };
        bool ok = att_math_quat_normalize(&q);
        if (scales[i] == (temsys_real_t)0.0 || !isfinite((double)scales[i])) {
            audit_record(ctx, !ok, "quat_norm_invalid_rejected", "invalid norm accepted");
        } else if (ok) {
            long double n = sqrtl((long double)q.q0 * q.q0 + (long double)q.q1 * q.q1 +
                                  (long double)q.q2 * q.q2 + (long double)q.q3 * q.q3);
            audit_check_near(ctx, "quat_norm_unit", n, 1.0L, AUDIT_TIER_C_NORM, AUDIT_TIER_C_NORM);
        } else {
            char msg[128];
            snprintf(msg, sizeof(msg), "valid non-zero quaternion scaled by %.3Le rejected by normalize",
                     (long double)scales[i]);
            audit_record(ctx, false, "quat_norm_valid_scale_rejected", msg);
        }
    }

    /* 5,000 random orientations: Euler -> Quat -> RotMat & Euler round-trip */
    for (int i = 0; i < 5000; ++i) {
        ctx->cases_run++;
        const double roll = audit_rng_uniform(&rng, -3.13, 3.13);
        const double pitch = audit_rng_uniform(&rng, -1.50, 1.50);
        const double yaw = audit_rng_uniform(&rng, -3.13, 3.13);
        att_euler_t e_in = { (temsys_real_t)roll, (temsys_real_t)pitch, (temsys_real_t)yaw };
        att_quat_t q;
        att_math_euler_rad_to_quat(&e_in, &q);

        long double norm = sqrtl((long double)q.q0 * q.q0 + (long double)q.q1 * q.q1 +
                                 (long double)q.q2 * q.q2 + (long double)q.q3 * q.q3);
        audit_check_near(ctx, "euler_to_quat_norm", norm, 1.0L, AUDIT_TIER_C_NORM, AUDIT_TIER_C_NORM);

        att_euler_t e_out;
        att_math_quat_to_euler_rad(&q, &e_out);
        audit_check_near(ctx, "euler_rt_roll", (long double)e_out.roll, (long double)e_in.roll,
                         AUDIT_TIER_A_REL, AUDIT_TIER_A_ABS_ZERO * 10.0L);
        audit_check_near(ctx, "euler_rt_pitch", (long double)e_out.pitch, (long double)e_in.pitch,
                         AUDIT_TIER_A_REL, AUDIT_TIER_A_ABS_ZERO * 10.0L);
        audit_check_near(ctx, "euler_rt_yaw", (long double)e_out.yaw, (long double)e_in.yaw,
                         AUDIT_TIER_A_REL, AUDIT_TIER_A_ABS_ZERO * 10.0L);

        /* Rotation matrix orthogonality R^T R = I, det(R) = +1, and antipodal R(q) == R(-q) */
        temsys_real_t R[9], R_neg[9];
        att_math_quat_to_rotmat(&q, R);
        att_quat_t q_neg = { -q.q0, -q.q1, -q.q2, -q.q3 };
        att_math_quat_to_rotmat(&q_neg, R_neg);

        for (int r = 0; r < 3; ++r) {
            for (int c = 0; c < 3; ++c) {
                long double dot = 0.0L;
                for (int k = 0; k < 3; ++k) {
                    dot += (long double)R[k * 3 + r] * (long double)R[k * 3 + c];
                }
                long double exp_v = (r == c) ? 1.0L : 0.0L;
                audit_check_near(ctx, "rotmat_ortho", dot, exp_v, AUDIT_TIER_A_REL, AUDIT_TIER_A_ABS_ZERO * 10.0L);
                audit_check_near(ctx, "rotmat_antipodal", (long double)R[r * 3 + c], (long double)R_neg[r * 3 + c],
                                 AUDIT_TIER_A_REL, AUDIT_TIER_A_ABS_ZERO);
            }
        }
        long double det = (long double)R[0] * ((long double)R[4] * R[8] - (long double)R[5] * R[7]) -
                          (long double)R[1] * ((long double)R[3] * R[8] - (long double)R[5] * R[6]) +
                          (long double)R[2] * ((long double)R[3] * R[7] - (long double)R[4] * R[6]);
        audit_check_near(ctx, "rotmat_det", det, 1.0L, AUDIT_TIER_A_REL, AUDIT_TIER_A_ABS_ZERO * 10.0L);

        /* Verify R * v matches long double quaternion sandwich q * v * q^-1 */
        long double vx = (long double)audit_rng_uniform(&rng, -10.0, 10.0);
        long double vy = (long double)audit_rng_uniform(&rng, -10.0, 10.0);
        long double vz = (long double)audit_rng_uniform(&rng, -10.0, 10.0);
        long double rx = (long double)R[0] * vx + (long double)R[1] * vy + (long double)R[2] * vz;
        long double ry = (long double)R[3] * vx + (long double)R[4] * vy + (long double)R[5] * vz;
        long double rz = (long double)R[6] * vx + (long double)R[7] * vy + (long double)R[8] * vz;
        /* Direct ZYX rotation oracle: Rz(yaw)*Ry(pitch)*Rx(roll)*v */
        long double cr = cosl((long double)e_in.roll), sr = sinl((long double)e_in.roll);
        long double cp = cosl((long double)e_in.pitch), sp = sinl((long double)e_in.pitch);
        long double cy = cosl((long double)e_in.yaw), sy = sinl((long double)e_in.yaw);
        long double x1 = vx, y1 = cr * vy - sr * vz, z1 = sr * vy + cr * vz;
        long double x2 = cp * x1 + sp * z1, y2 = y1, z2 = -sp * x1 + cp * z1;
        long double x3 = cy * x2 - sy * y2, y3 = sy * x2 + cy * y2, z3 = z2;
        audit_check_near(ctx, "rotmat_vs_zyx_x", rx, x3, AUDIT_TIER_A_REL * 5.0L, AUDIT_TIER_A_ABS_ZERO * 50.0L);
        audit_check_near(ctx, "rotmat_vs_zyx_y", ry, y3, AUDIT_TIER_A_REL * 5.0L, AUDIT_TIER_A_ABS_ZERO * 50.0L);
        audit_check_near(ctx, "rotmat_vs_zyx_z", rz, z3, AUDIT_TIER_A_REL * 5.0L, AUDIT_TIER_A_ABS_ZERO * 50.0L);
    }

    /* Gimbal lock singularity checks (+pi/2 and -pi/2) */
    const double gimbal_pitches[] = { 1.5707963267948966, -1.5707963267948966 };
    for (size_t i = 0; i < 2; ++i) {
        ctx->cases_run++;
        att_euler_t e = { (temsys_real_t)0.4, (temsys_real_t)gimbal_pitches[i], (temsys_real_t)-0.7 };
        att_quat_t q;
        att_math_euler_rad_to_quat(&e, &q);
        att_euler_t e_out;
        att_math_quat_to_euler_rad(&q, &e_out);
        audit_record(ctx, isfinite((double)e_out.roll) && isfinite((double)e_out.pitch) && isfinite((double)e_out.yaw),
                     "gimbal_lock_finite", "non-finite Euler output at +/-pi/2");
        /* Reconstructed quaternion from Euler must match same rotation R */
        att_quat_t q2;
        att_math_euler_rad_to_quat(&e_out, &q2);
        long double dot = fabsl((long double)q.q0 * q2.q0 + (long double)q.q1 * q2.q1 +
                                (long double)q.q2 * q2.q2 + (long double)q.q3 * q2.q3);
        audit_check_near(ctx, "gimbal_lock_geodesic", dot, 1.0L, AUDIT_TIER_A_REL * 10.0L, AUDIT_TIER_A_ABS_ZERO * 100.0L);
    }
}

static void test_sig_utils_wrap_pi_termination(audit_ctx_t *ctx)
{
    /* Verify O(1)/bounded termination on extreme and non-finite inputs via forked alarm guard */
    temsys_real_t inputs[] = {
        audit_make_inf(false),
        audit_make_inf(true),
        (temsys_real_t)1.0e9,
        (temsys_real_t)-1.0e9,
    };
    const char *labels[] = {
        "wrap_pi_pos_inf_hang",
        "wrap_pi_neg_inf_hang",
        "wrap_pi_1e9_hang",
        "wrap_pi_neg_1e9_hang",
    };
    for (size_t i = 0; i < 4; ++i) {
        ctx->cases_run++;
        int sig = 0;
        bool ok = run_bounded_child(call_wrap_pi_arg, &inputs[i], &sig);
        char msg[128];
        snprintf(msg, sizeof(msg), "did not terminate within 1 s (signal=%d, input=%.3Le)",
                 sig, (long double)inputs[i]);
        audit_record(ctx, ok, labels[i], msg);
    }

    /* Check sig_utils_envelope overflow on valid finite values whose squares overflow */
    ctx->cases_run++;
#if TEMSYS_USE_DOUBLE
    temsys_real_t big = (temsys_real_t)1.0e200;
#else
    temsys_real_t big = (temsys_real_t)1.0e25;
#endif
    temsys_real_t env = sig_utils_envelope(big, (temsys_real_t)0.0);
    audit_record(ctx, isfinite((double)env), "envelope_intermediate_overflow",
                 "sig_utils_envelope overflowed to Inf on finite input");
}

static void test_calibration_representatives(audit_ctx_t *ctx)
{
    /* Calibration across 1 representative per family with heap trap armed */
    audit_heap_trap_arm();

    /* 1. flt_biquad */
    ctx->cases_run++;
    flt_biquad_storage_t bq_st;
    temsys_real_t bq_buf[FLT_BIQUAD_BUFFER_SIZE(1, 1)];
    flt_biquad_section_t sec = { (temsys_real_t)0.2, (temsys_real_t)0.4, (temsys_real_t)0.2,
                                 (temsys_real_t)-0.3, (temsys_real_t)0.1 };
    flt_biquad_config_t bq_cfg = { .dim = 1, .num_sections = 1, .sections = &sec, .memory_buffer = bq_buf };
    flt_biquad_handle_t bq = NULL;
    audit_record(ctx, flt_biquad_init(&bq_st, &bq_cfg, &bq) == TEMSYS_OK, "calib_biquad_init", "init failed");
    temsys_real_t y = 0;
    audit_record(ctx, flt_biquad_process_scalar(bq, (temsys_real_t)1.0, &y) == TEMSYS_OK, "calib_biquad_step", "step failed");
    audit_check_near(ctx, "calib_biquad_y0", (long double)y, 0.2L, AUDIT_TIER_A_REL, AUDIT_TIER_A_ABS_ZERO);

    /* 2. obs_kalman */
    ctx->cases_run++;
    obs_kalman_storage_t kf_st;
    obs_kalman_config_t kf_cfg = { .model = OBS_KALMAN_MODEL_CV, .process_noise = (temsys_real_t)0.1,
                                   .initial_cov = (temsys_real_t)1.0, .gate_sigma = (temsys_real_t)0.0 };
    obs_kalman_handle_t kf = NULL;
    audit_record(ctx, obs_kalman_init(&kf_st, &kf_cfg, &kf) == TEMSYS_OK, "calib_kalman_init", "init failed");
    audit_record(ctx, obs_kalman_predict(kf, (temsys_real_t)0.01) == TEMSYS_OK, "calib_kalman_pred", "predict failed");
    audit_record(ctx, obs_kalman_update(kf, (temsys_real_t)1.0, (temsys_real_t)0.1) == TEMSYS_OK, "calib_kalman_upd", "update failed");

    /* 3. att_madgwick */
    ctx->cases_run++;
    att_madgwick_storage_t mg_st;
    att_madgwick_config_t mg_cfg = ATT_MADGWICK_CONFIG_DEFAULT((temsys_real_t)0.01);
    att_madgwick_handle_t mg = NULL;
    audit_record(ctx, att_madgwick_init(&mg_st, &mg_cfg, &mg) == TEMSYS_OK, "calib_madgwick_init", "init failed");
    audit_record(ctx, att_madgwick_update_6dof(mg, 0, 0, 0, 0, 0, (temsys_real_t)9.81) == TEMSYS_OK, "calib_madgwick_step", "step failed");

    /* 4. ctrl_pid */
    ctx->cases_run++;
    ctrl_pid_storage_t pid_st;
    temsys_real_t pid_buf[CTRL_PID_BUFFER_SIZE(1)];
    ctrl_pid_config_t pid_cfg = CTRL_PID_CONFIG_DEFAULT(1, (temsys_real_t)0.01, (temsys_real_t)2.0,
                                                        (temsys_real_t)0.5, (temsys_real_t)0.1, pid_buf);
    ctrl_pid_handle_t pid = NULL;
    audit_record(ctx, ctrl_pid_init(&pid_st, &pid_cfg, &pid) == TEMSYS_OK, "calib_pid_init", "init failed");
    temsys_real_t u = 0;
    audit_record(ctx, ctrl_pid_process_scalar(pid, (temsys_real_t)1.0, (temsys_real_t)0.0, (temsys_real_t)0.0, NULL, &u) == TEMSYS_OK,
                 "calib_pid_step", "step failed");

    audit_heap_trap_disarm();
    audit_record(ctx, audit_heap_trap_count() == 0ULL, "calib_zero_heap", "heap allocation detected");
}

int main(void)
{
    audit_ctx_t ctx;
    audit_ctx_init(&ctx, "stage1_core_calib");

    test_core_types_and_macros(&ctx);
    test_core_att_math(&ctx);
    test_sig_utils_wrap_pi_termination(&ctx);
    test_calibration_representatives(&ctx);

    audit_ctx_summary(&ctx);
    return (ctx.checks_failed == 0ULL) ? 0 : 1;
}
