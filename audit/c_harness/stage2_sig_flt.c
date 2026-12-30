#include "audit_common.h"
#include "flt_abg.h"
#include "flt_biquad.h"
#include "flt_complementary.h"
#include "flt_diff.h"
#include "flt_ema.h"
#include "flt_lpf.h"
#include "flt_median.h"
#include "flt_notch.h"
#include "sig_spectral.h"
#include "sig_utils.h"

static int cmp_ld(const void *a, const void *b)
{
    long double da = *(const long double *)a;
    long double db = *(const long double *)b;
    return (da > db) - (da < db);
}

/* ==================== 1. sig_utils ==================== */
static uint64_t audit_sig_utils(void)
{
    audit_ctx_t ctx;
    audit_ctx_init(&ctx, "sig_utils");
    audit_rng_t rng = { 0xA1001ULL };

    for (int i = -100; i <= 100; ++i) {
        ctx.cases_run++;
        temsys_real_t x = (temsys_real_t)(i * 0.05);
        temsys_real_t dz = sig_utils_deadzone(x, (temsys_real_t)0.5);
        long double exp = (fabsl((long double)x) <= 0.5L)
                              ? 0.0L
                              : ((x > 0) ? ((long double)x - 0.5L) : ((long double)x + 0.5L));
        audit_check_near(&ctx, "deadzone_sweep", (long double)dz, exp, AUDIT_TIER_A_REL, AUDIT_TIER_A_ABS_ZERO);
    }
    ctx.cases_run++;
    audit_record(&ctx, isnan((double)sig_utils_deadzone(audit_make_qnan(), (temsys_real_t)0.5)),
                 "deadzone_nan_preserved", "sig_utils_deadzone silently converted NaN into 0.0");

    /* Phase unwrap: 20,000-step multi-turn accumulation + NaN immutability */
    sig_utils_unwrap_t u;
    audit_record(&ctx, sig_utils_unwrap_init(&u) == TEMSYS_OK, "unwrap_init", "init failed");
    long double true_phase = 0.0L;
    for (int k = 0; k < 20000; ++k) {
        ctx.cases_run++;
        true_phase += 0.37L;
        long double wrapped = remainderl(true_phase, 2.0L * AUDIT_PI_L);
        temsys_real_t out = 0;
        audit_record(&ctx, sig_utils_unwrap_step(&u, (temsys_real_t)wrapped, &out) == TEMSYS_OK,
                     "unwrap_step", "step failed");
        if (k == 19999) {
            audit_check_near(&ctx, "unwrap_20k_drift", (long double)out, true_phase,
                             AUDIT_TIER_A_REL * 10.0L, AUDIT_TIER_A_ABS_ZERO * 100.0L);
        }
    }
    ctx.cases_run++;
    temsys_real_t snap_u = u.unwrapped;
    temsys_real_t dummy = 0;
    audit_record(&ctx, sig_utils_unwrap_step(&u, audit_make_qnan(), &dummy) == TEMSYS_ERR_NON_FINITE,
                 "unwrap_nan_err", "NaN accepted");
    audit_record(&ctx, u.unwrapped == snap_u, "unwrap_nan_immutable", "state mutated on NaN");

    /* Instantaneous frequency sweep (10 Hz to 450 Hz at fs=1000 Hz) */
    const double fs = 1000.0;
    const double dt = 1.0 / fs;
    for (int f_idx = 1; f_idx <= 45; ++f_idx) {
        ctx.cases_run++;
        double f_hz = f_idx * 10.0;
        sig_utils_unwrap_init(&u);
        temsys_real_t est_f = 0;
        for (int k = 0; k < 20; ++k) {
            double ph = 2.0 * (double)AUDIT_PI_L * f_hz * k * dt;
            audit_record(&ctx, sig_utils_inst_freq_step(&u, (temsys_real_t)cos(ph),
                                                        (temsys_real_t)sin(ph),
                                                        (temsys_real_t)dt, &est_f) == TEMSYS_OK,
                         "inst_freq_ok", "step failed");
        }
        audit_check_near(&ctx, "inst_freq_tone", (long double)est_f, (long double)f_hz,
                         AUDIT_TIER_A_REL * 20.0L, AUDIT_TIER_A_ABS_ZERO * 100.0L);
    }
    ctx.cases_run++;
    audit_record(&ctx, sig_utils_inst_freq_step(&u, 1, 0, (temsys_real_t)0.0, &dummy) == TEMSYS_ERR_INVALID_ARG,
                 "inst_freq_dt0", "dt=0 accepted");
    audit_record(&ctx, sig_utils_inst_freq_step(&u, 1, 0, (temsys_real_t)-0.01, &dummy) == TEMSYS_ERR_INVALID_ARG,
                 "inst_freq_dt_neg", "dt<0 accepted");

    /* Welford online statistics: high DC offset cancellation + RMS overflow test */
    sig_utils_stats_t st_w;
    sig_utils_stats_init(&st_w);
    const int N_stats = 20000;
    const double dc_offset = TEMSYS_USE_DOUBLE ? 1e8 : 1e5;
    long double *vals = (long double *)malloc((size_t)N_stats * sizeof(long double));
    long double sum_ld = 0.0L, sum_sq_ld = 0.0L;
    for (int i = 0; i < N_stats; ++i) {
        temsys_real_t vr = (temsys_real_t)(dc_offset + audit_rng_normal(&rng));
        vals[i] = (long double)vr;
        sum_ld += vals[i];
        sum_sq_ld += vals[i] * vals[i];
        sig_utils_stats_update(&st_w, vr);
    }
    long double mean_ld = sum_ld / (long double)N_stats;
    long double var_num = 0.0L;
    for (int i = 0; i < N_stats; ++i) {
        long double d = vals[i] - mean_ld;
        var_num += d * d;
    }
    long double var_ld = var_num / (long double)(N_stats - 1);
    long double rms_ld = sqrtl(sum_sq_ld / (long double)N_stats);
    sig_utils_stats_summary_t summ;
    ctx.cases_run++;
    sig_utils_stats_get(&st_w, &summ);
    audit_check_near(&ctx, "welford_mean_dc", (long double)summ.mean, mean_ld,
                     AUDIT_TIER_A_REL * 5.0L, AUDIT_TIER_A_ABS_ZERO);
    audit_check_near(&ctx, "welford_var_dc", (long double)summ.variance, var_ld,
                     TEMSYS_USE_DOUBLE ? 1e-6L : 1e-2L, 1e-3L);
    audit_check_near(&ctx, "welford_rms_dc", (long double)summ.rms, rms_ld,
                     TEMSYS_USE_DOUBLE ? 1e-9L : 5e-3L, 1e-3L);
    free(vals);

    /* RMS sum_sq overflow on large finite samples */
    ctx.cases_run++;
    sig_utils_stats_init(&st_w);
#if TEMSYS_USE_DOUBLE
    temsys_real_t big_s = (temsys_real_t)1.0e200;
#else
    temsys_real_t big_s = (temsys_real_t)1.0e25;
#endif
    sig_utils_stats_update(&st_w, big_s);
    sig_utils_stats_get(&st_w, &summ);
    audit_record(&ctx, isfinite((double)summ.rms), "stats_rms_finite_on_large",
                 "sig_utils_stats sum_sq overflowed RMS to Inf on finite sample");

    /* Voter: median, weighted, outlier, zero/negative variance exclusion, all-NaN */
    sig_utils_voter_config_t vcfg = { .mode = SIG_UTILS_VOTER_MEDIAN, .max_spread = (temsys_real_t)1.0 };
    temsys_real_t v_in[5] = { 10.0f, 10.1f, 9.9f, 50.0f, 10.05f };
    temsys_real_t v_out = 0;
    temsys_fault_flags_t v_flags = 0;
    ctx.cases_run++;
    audit_record(&ctx, sig_utils_vote(&vcfg, v_in, NULL, 5, &v_out, &v_flags) == TEMSYS_OK, "voter_med_ok", "failed");
    audit_check_near(&ctx, "voter_med_val", (long double)v_out, 10.05L, 1e-5L, 1e-5L);
    audit_record(&ctx, (v_flags & TEMSYS_FAULT_OUT_OF_RANGE) != 0u, "voter_med_outlier_flag", "outlier not flagged");

    vcfg.mode = SIG_UTILS_VOTER_WEIGHTED;
    temsys_real_t v_in3[3] = { 10.0f, 11.0f, 10.0f };
    temsys_real_t v_var3[3] = { 1.0f, 4.0f, 1.0f };
    ctx.cases_run++;
    audit_record(&ctx, sig_utils_vote(&vcfg, v_in3, v_var3, 3, &v_out, &v_flags) == TEMSYS_OK, "voter_w_ok", "failed");
    /* Weights: 1, 0.25, 1 => (10 + 2.75 + 10) / 2.25 = 22.75 / 2.25 */
    audit_check_near(&ctx, "voter_weighted_oracle", (long double)v_out, 22.75L / 2.25L,
                     AUDIT_TIER_A_REL, AUDIT_TIER_A_ABS_ZERO);

    /* CUSUM positive & negative shift detection */
    sig_utils_cusum_t cus;
    ctx.cases_run++;
    audit_record(&ctx, sig_utils_cusum_init(&cus, 0, (temsys_real_t)-1.0, (temsys_real_t)5.0) == TEMSYS_ERR_INVALID_ARG,
                 "cusum_neg_drift", "negative drift accepted");
    audit_record(&ctx, sig_utils_cusum_init(&cus, (temsys_real_t)10.0, (temsys_real_t)0.5, (temsys_real_t)5.0) == TEMSYS_OK,
                 "cusum_init", "init failed");
    int ev_pos = 0, ev_neg = 0;
    for (int k = 0; k < 20; ++k) {
        int ev = 0;
        sig_utils_cusum_update(&cus, (temsys_real_t)12.0, &ev);
        if (ev > 0) ev_pos = 1;
    }
    sig_utils_cusum_reset(&cus);
    for (int k = 0; k < 20; ++k) {
        int ev = 0;
        sig_utils_cusum_update(&cus, (temsys_real_t)8.0, &ev);
        if (ev < 0) ev_neg = 1;
    }
    audit_record(&ctx, ev_pos == 1 && ev_neg == 1, "cusum_bilateral", "missed positive or negative shift");

    audit_ctx_summary(&ctx);
    return ctx.checks_failed;
}

/* ==================== 2. sig_spectral ==================== */
static uint64_t audit_sig_spectral(void)
{
    audit_ctx_t ctx;
    audit_ctx_init(&ctx, "sig_spectral");
    const double fs = 1000.0;

    /* Goertzel sweep across 30 interior bins x 3 block sizes vs exact long-double DFT */
    const size_t blocks[] = { 64, 128, 256 };
    for (size_t bi = 0; bi < 3; ++bi) {
        size_t N = blocks[bi];
        for (int k_bin = 1; k_bin < 30; k_bin += 3) {
            ctx.cases_run++;
            double f_hz = (double)k_bin * fs / (double)N;
            sig_spectral_goertzel_t g;
            audit_record(&ctx, sig_spectral_goertzel_init(&g, (temsys_real_t)f_hz, (temsys_real_t)fs, N) == TEMSYS_OK,
                         "goertzel_init", "init failed");
            long double re = 0.0L, im = 0.0L;
            long double w = 2.0L * AUDIT_PI_L * (long double)f_hz / (long double)fs;
            bool ready = false;
            for (size_t n = 0; n < N; ++n) {
                temsys_real_t x = (temsys_real_t)(1.5 * cos((double)w * (double)n + 0.4) +
                                                  0.7 * sin(2.0 * (double)w * (double)n));
                re += (long double)x * cosl(w * (long double)n);
                im -= (long double)x * sinl(w * (long double)n);
                sig_spectral_goertzel_push(&g, x, &ready);
            }
            audit_record(&ctx, ready, "goertzel_ready", "block not ready");
            temsys_real_t pwr = 0, mag = 0;
            sig_spectral_goertzel_get_power(&g, &pwr);
            sig_spectral_goertzel_get_magnitude(&g, &mag);
            long double exp_pwr = re * re + im * im;
            long double exp_amp = 2.0L * sqrtl(exp_pwr) / (long double)N;
            audit_check_near(&ctx, "goertzel_power", (long double)pwr, exp_pwr,
                             AUDIT_TIER_A_REL * 20.0L, AUDIT_TIER_A_ABS_ZERO * 100.0L);
            audit_check_near(&ctx, "goertzel_amp", (long double)mag, exp_amp,
                             AUDIT_TIER_A_REL * 20.0L, AUDIT_TIER_A_ABS_ZERO * 100.0L);
        }
    }

    /* Goertzel DC (target_freq_hz = 0) amplitude check on constant DC signal x[n] = 1.0 */
    ctx.cases_run++;
    sig_spectral_goertzel_t g_dc;
    audit_record(&ctx, sig_spectral_goertzel_init(&g_dc, (temsys_real_t)0.0, (temsys_real_t)fs, 64) == TEMSYS_OK,
                 "goertzel_dc_init", "DC init failed");
    for (size_t n = 0; n < 64; ++n) {
        sig_spectral_goertzel_push(&g_dc, (temsys_real_t)1.0, NULL);
    }
    temsys_real_t dc_mag = 0;
    sig_spectral_goertzel_get_magnitude(&g_dc, &dc_mag);
    audit_check_near(&ctx, "goertzel_dc_amplitude", (long double)dc_mag, 1.0L,
                     AUDIT_TIER_A_REL * 10.0L, AUDIT_TIER_A_ABS_ZERO * 10.0L);

    /* Radix-2 RFFT: N = 8..1024 exact DFT comparison + Hann window + Parseval + NaN */
    const size_t fft_lens[] = { 8, 16, 32, 64, 128, 256, 512, 1024 };
    audit_rng_t rng = { 0xB2002ULL };
    for (size_t li = 0; li < 8; ++li) {
        size_t N = fft_lens[li];
        temsys_real_t *work = (temsys_real_t *)malloc(SIG_SPECTRAL_RFFT_BUFFER_SIZE(N) * sizeof(temsys_real_t));
        temsys_real_t *x = (temsys_real_t *)malloc(N * sizeof(temsys_real_t));
        temsys_real_t *mag = (temsys_real_t *)malloc((N / 2u + 1u) * sizeof(temsys_real_t));

        for (int win = 0; win <= 1; ++win) {
            ctx.cases_run++;
            sig_spectral_rfft_t rfft;
            audit_record(&ctx, sig_spectral_rfft_init(&rfft, N, win != 0, work) == TEMSYS_OK, "rfft_init", "init failed");
            size_t tone_bin = (N >= 16) ? (N / 8u + 1u) : 2u;
            long double time_energy = 0.0L;
            for (size_t n = 0; n < N; ++n) {
                double s = 0.5 + 2.0 * cos(2.0 * (double)AUDIT_PI_L * (double)tone_bin * (double)n / (double)N + 0.3)
                         + 0.3 * audit_rng_uniform(&rng, -1.0, 1.0);
                x[n] = (temsys_real_t)s;
                long double wv = win ? (0.5L * (1.0L - cosl(2.0L * AUDIT_PI_L * (long double)n / (long double)N))) : 1.0L;
                long double xw = (long double)x[n] * wv;
                time_energy += xw * xw;
            }
            audit_record(&ctx, sig_spectral_rfft_compute(&rfft, x, mag) == TEMSYS_OK, "rfft_compute", "compute failed");

            /* Compare every bin against exact long-double DFT for N <= 256 AND for N = 1024 */
            if (!win && (N <= 256 || N == 1024)) {
                long double freq_energy = 0.0L;
                for (size_t k = 0; k <= N / 2u; ++k) {
                    long double re = 0.0L, im = 0.0L;
                    for (size_t n = 0; n < N; ++n) {
                        long double ang = 2.0L * AUDIT_PI_L * (long double)k * (long double)n / (long double)N;
                        re += (long double)x[n] * cosl(ang);
                        im -= (long double)x[n] * sinl(ang);
                    }
                    long double dft_mag = sqrtl(re * re + im * im);
                    long double exp_m = (k == 0 || k == N / 2u) ? (dft_mag / (long double)N)
                                                                : (2.0L * dft_mag / (long double)N);
                    audit_check_near(&ctx, (N == 1024) ? "rfft_1024_twiddle_drift" : "rfft_bin_vs_dft",
                                     (long double)mag[k], exp_m,
                                     AUDIT_TIER_A_REL * 10.0L, AUDIT_TIER_A_ABS_ZERO * 50.0L);
                    long double raw = (k == 0 || k == N / 2u) ? ((long double)mag[k] * (long double)N)
                                                              : (0.5L * (long double)mag[k] * (long double)N);
                    long double wt = (k == 0 || k == N / 2u) ? 1.0L : 2.0L;
                    freq_energy += wt * raw * raw;
                }
                audit_check_near(&ctx, "rfft_parseval", freq_energy / (long double)N, time_energy,
                                 AUDIT_TIER_A_PARSEVAL, 1e-6L);
            }
            size_t pk_bin = 0;
            temsys_real_t pk_f = 0, pk_m = 0;
            audit_record(&ctx, sig_spectral_rfft_peak_freq(mag, N, (temsys_real_t)fs, &pk_bin, &pk_f, &pk_m) == TEMSYS_OK,
                         "rfft_peak", "peak failed");
            audit_record(&ctx, pk_bin == tone_bin, "rfft_peak_bin", "peak bin mismatch");
        }

        /* NaN inside mag_bins[1] for peak_freq */
        if (N == 16) {
            ctx.cases_run++;
            mag[1] = audit_make_qnan();
            size_t pk_bin = 0;
            temsys_real_t pk_f = 0, pk_m = 0;
            temsys_status_t st_pk = sig_spectral_rfft_peak_freq(mag, N, (temsys_real_t)fs, &pk_bin, &pk_f, &pk_m);
            audit_record(&ctx, st_pk != TEMSYS_OK || isfinite((double)pk_m), "rfft_peak_nan_bin1",
                         "sig_spectral_rfft_peak_freq returned TEMSYS_OK with NaN peak when mag_bins[1] is NaN");
        }

        free(work);
        free(x);
        free(mag);
    }

    audit_ctx_summary(&ctx);
    return ctx.checks_failed;
}

/* ==================== 3. flt_ema ==================== */
static uint64_t audit_flt_ema(void)
{
    audit_ctx_t ctx;
    audit_ctx_init(&ctx, "flt_ema");
    audit_rng_t rng = { 0xC3003ULL };
    const double alphas[] = { 1e-4, 0.01, 0.1, 0.5, 0.99, 1.0 };

    for (size_t ai = 0; ai < 6; ++ai) {
        ctx.cases_run++;
        flt_ema_storage_t st;
        temsys_real_t buf[FLT_EMA_BUFFER_SIZE(4)];
        flt_ema_config_t cfg = FLT_EMA_CONFIG_DEFAULT(4, (temsys_real_t)alphas[ai], buf);
        flt_ema_handle_t h = NULL;
        audit_record(&ctx, flt_ema_init(&st, &cfg, &h) == TEMSYS_OK, "ema_init", "init failed");

        long double ref[4] = { 0.0L, 0.0L, 0.0L, 0.0L };
        temsys_real_t in[4], out[4];
        const long double a = (long double)(temsys_real_t)alphas[ai];
        for (int k = 0; k < 200; ++k) {
            for (int c = 0; c < 4; ++c) in[c] = (temsys_real_t)audit_rng_uniform(&rng, -10.0, 10.0);
            audit_record(&ctx, flt_ema_process(h, in, out) == TEMSYS_OK, "ema_proc", "process failed");
            for (int c = 0; c < 4; ++c) {
                ref[c] = a * (long double)in[c] + (1.0L - a) * ref[c];
                audit_check_near(&ctx, "ema_oracle", (long double)out[c], ref[c],
                                 AUDIT_TIER_A_REL * 5.0L, AUDIT_TIER_A_ABS_ZERO * 5.0L);
            }
        }
        /* NaN immutability */
        temsys_real_t snap[4], after[4];
        flt_ema_get_average(h, snap);
        in[2] = audit_make_qnan();
        audit_record(&ctx, flt_ema_process(h, in, out) == TEMSYS_ERR_NON_FINITE, "ema_nan_err", "NaN accepted");
        flt_ema_get_average(h, after);
        audit_record(&ctx, memcmp(snap, after, sizeof(snap)) == 0, "ema_nan_immutable", "mutated on NaN");
        /* Reset bit-exactness */
        audit_record(&ctx, flt_ema_reset(h) == TEMSYS_OK, "ema_reset", "reset failed");
        flt_ema_get_average(h, after);
        for (int c = 0; c < 4; ++c) audit_record(&ctx, after[c] == (temsys_real_t)0.0, "ema_reset_zero", "non-zero");
        /* Use-after-deinit */
        audit_record(&ctx, flt_ema_deinit(h) == TEMSYS_OK, "ema_deinit", "deinit failed");
        in[2] = (temsys_real_t)1.0;
        audit_record(&ctx, flt_ema_process(h, in, out) == TEMSYS_ERR_INVALID_STATE, "ema_use_after_deinit", "accepted");
    }

    audit_ctx_summary(&ctx);
    return ctx.checks_failed;
}

/* ==================== 4. flt_lpf ==================== */
static uint64_t audit_flt_lpf(void)
{
    audit_ctx_t ctx;
    audit_ctx_init(&ctx, "flt_lpf");
    const double ratios[] = { 1e-4, 1e-3, 0.01, 0.05, 0.1, 0.25, 0.49 };
    const double dt = 0.001;

    for (size_t ri = 0; ri < 7; ++ri) {
        ctx.cases_run++;
        double fc = ratios[ri] / dt;
        flt_lpf_storage_t st;
        temsys_real_t buf[FLT_LPF_BUFFER_SIZE(1)];
        flt_lpf_config_t cfg = FLT_LPF_CONFIG_CUTOFF(1, (temsys_real_t)fc, (temsys_real_t)dt, buf);
        flt_lpf_handle_t h = NULL;
        audit_record(&ctx, flt_lpf_init(&st, &cfg, &h) == TEMSYS_OK, "lpf_init", "init failed");

        long double wdt = 2.0L * AUDIT_PI_L * (long double)(temsys_real_t)fc * (long double)(temsys_real_t)dt;
        long double alpha = wdt / (1.0L + wdt);
        long double y_ref = 0.0L;
        for (int k = 0; k < 200; ++k) {
            temsys_real_t u = (k < 100) ? (temsys_real_t)1.0 : (temsys_real_t)-1.0;
            temsys_real_t y = 0;
            audit_record(&ctx, flt_lpf_process_scalar(h, u, &y) == TEMSYS_OK, "lpf_proc", "process failed");
            y_ref = alpha * (long double)u + (1.0L - alpha) * y_ref;
            audit_check_near(&ctx, "lpf_be_oracle", (long double)y, y_ref,
                             AUDIT_TIER_A_REL * 5.0L, AUDIT_TIER_A_ABS_ZERO * 5.0L);
        }
    }
    /* Nyquist check: fc = 600 Hz at fs = 1000 Hz */
    flt_lpf_storage_t st;
    temsys_real_t buf[FLT_LPF_BUFFER_SIZE(1)];
    flt_lpf_handle_t h = NULL;
    flt_lpf_config_t nyq = FLT_LPF_CONFIG_CUTOFF(1, (temsys_real_t)600.0, (temsys_real_t)0.001, buf);
    ctx.cases_run++;
    audit_record(&ctx, flt_lpf_init(&st, &nyq, &h) == TEMSYS_ERR_INVALID_ARG,
                 "lpf_cutoff_above_nyquist", "flt_lpf accepted fc=600 Hz at fs=1000 Hz (above Nyquist)");

    audit_ctx_summary(&ctx);
    return ctx.checks_failed;
}

/* ==================== 5. flt_abg ==================== */
static uint64_t audit_flt_abg(void)
{
    audit_ctx_t ctx;
    audit_ctx_init(&ctx, "flt_abg");
    flt_abg_storage_t st;
    temsys_real_t buf[FLT_ABG_BUFFER_SIZE(1)];
    const temsys_real_t dt = (temsys_real_t)0.01;
    flt_abg_config_t cfg = FLT_ABG_CONFIG_DEFAULT(1, dt, (temsys_real_t)0.5, (temsys_real_t)0.1,
                                                  (temsys_real_t)0.005, buf);
    flt_abg_handle_t h = NULL;
    ctx.cases_run++;
    audit_record(&ctx, flt_abg_init(&st, &cfg, &h) == TEMSYS_OK, "abg_init", "init failed");

    long double x = 0.0L, v = 0.0L, a = 0.0L;
    const long double dtl = (long double)dt;
    const long double al = (long double)(temsys_real_t)0.5;
    const long double bl = (long double)(temsys_real_t)0.1;
    const long double gl = (long double)(temsys_real_t)0.005;
    for (int k = 0; k < 500; ++k) {
        ctx.cases_run++;
        long double t = (long double)k * dtl;
        temsys_real_t z = (temsys_real_t)(1.0L + 2.0L * t + 0.5L * 3.0L * t * t);
        flt_abg_output_scalar_t out;
        audit_record(&ctx, flt_abg_process_scalar(h, z, &out) == TEMSYS_OK, "abg_step", "step failed");
        long double xp = x + dtl * v + 0.5L * dtl * dtl * a;
        long double vp = v + dtl * a;
        long double r = (long double)z - xp;
        x = xp + al * r;
        v = vp + (bl / dtl) * r;
        a = a + (2.0L * gl / (dtl * dtl)) * r;
        if (k == 499) {
            audit_check_near(&ctx, "abg_pos_oracle", (long double)out.position, x,
                             AUDIT_TIER_A_REL * 50.0L, AUDIT_TIER_A_ABS_ZERO * 100.0L);
            audit_check_near(&ctx, "abg_vel_oracle", (long double)out.velocity, v,
                             AUDIT_TIER_A_REL * 50.0L, AUDIT_TIER_A_ABS_ZERO * 100.0L);
            audit_check_near(&ctx, "abg_acc_oracle", (long double)out.acceleration, a,
                             AUDIT_TIER_A_REL * 100.0L, AUDIT_TIER_A_ABS_ZERO * 200.0L);
        }
    }
    /* Jury stability check for direct gains */
    ctx.cases_run++;
    flt_abg_config_t uns = FLT_ABG_CONFIG_DEFAULT(1, dt, (temsys_real_t)0.9, (temsys_real_t)3.0,
                                                  (temsys_real_t)2.0, buf);
    audit_record(&ctx, flt_abg_init(&st, &uns, &h) == TEMSYS_ERR_INVALID_ARG,
                 "abg_unstable_gains_rejected", "flt_abg accepted Jury-unstable direct gains (alpha=0.9, beta=3.0, gamma=2.0)");

    /* Statistical mode sweep */
    const double manevs[] = { 1e-3, 0.1, 10.0, 1e4 };
    for (size_t i = 0; i < 4; ++i) {
        ctx.cases_run++;
        flt_abg_config_t scfg;
        memset(&scfg, 0, sizeof(scfg));
        scfg.dim = 1;
        scfg.mode = FLT_ABG_INIT_STATISTICAL;
        scfg.sample_period_s = dt;
        scfg.statistical.maneuverability = (temsys_real_t)manevs[i];
        scfg.statistical.measurement_noise = (temsys_real_t)0.01;
        scfg.memory_buffer = buf;
        audit_record(&ctx, flt_abg_init(&st, &scfg, &h) == TEMSYS_OK, "abg_stat_init", "stat init failed");
        temsys_real_t ga = 0, gb = 0, gg = 0;
        flt_abg_get_coefficients(h, &ga, &gb, &gg);
        bool stable = (ga > 0 && ga < 1 && gb > 0 && gg > 0 &&
                       ((long double)gg < (long double)ga * (long double)gb / (2.0L - (long double)ga) + 1e-5L));
        audit_record(&ctx, stable, "abg_stat_jury_stable", "statistical gains outside Jury region");

        /* Empirical divergence check on constant input z = 1.0 over 500 steps */
        flt_abg_output_scalar_t out_s;
        temsys_real_t max_abs_pos = (temsys_real_t)0.0;
        for (int k = 0; k < 500; ++k) {
            flt_abg_process_scalar(h, (temsys_real_t)1.0, &out_s);
            if (!isfinite((double)out_s.position)) {
                max_abs_pos = audit_make_inf(false);
                break;
            }
            if (TEMSYS_FABS(out_s.position) > max_abs_pos) {
                max_abs_pos = TEMSYS_FABS(out_s.position);
            }
        }
        char emsg[128];
        snprintf(emsg, sizeof(emsg), "maneuver=%.3g a=%.4f b=%.4f g=%.4f max|pos|=%.3Le over 500 steps",
                 manevs[i], (double)ga, (double)gb, (double)gg, (long double)max_abs_pos);
        audit_record(&ctx, isfinite((double)max_abs_pos) && max_abs_pos < (temsys_real_t)10.0,
                     "abg_stat_step_bounded", emsg);
    }

    audit_ctx_summary(&ctx);
    return ctx.checks_failed;
}

/* ==================== 6. flt_median ==================== */
static uint64_t audit_flt_median(void)
{
    audit_ctx_t ctx;
    audit_ctx_init(&ctx, "flt_median");
    audit_rng_t rng = { 0xD4004ULL };
    const size_t wins[] = { 3, 5, 7, 15, 31 };

    for (size_t wi = 0; wi < 5; ++wi) {
        size_t W = wins[wi];
        flt_median_storage_t st;
        temsys_real_t *buf = (temsys_real_t *)malloc(FLT_MEDIAN_BUFFER_SIZE(1, W) * sizeof(temsys_real_t));
        flt_median_config_t cfg = { .dim = 1, .window_size = W, .memory_buffer = buf };
        flt_median_handle_t h = NULL;
        ctx.cases_run++;
        audit_record(&ctx, flt_median_init(&st, &cfg, &h) == TEMSYS_OK, "median_init", "init failed");

        long double ring[64];
        size_t fill = 0;
        for (int k = 0; k < 200; ++k) {
            ctx.cases_run++;
            temsys_real_t x = (k % 17 == 0) ? (temsys_real_t)1000.0
                                            : (temsys_real_t)audit_rng_uniform(&rng, -5.0, 5.0);
            temsys_real_t y = 0;
            audit_record(&ctx, flt_median_process_scalar(h, x, &y) == TEMSYS_OK, "median_step", "step failed");
            ring[(size_t)k % W] = (long double)x;
            if (fill < W) fill++;
            if (fill == W) {
                long double sorted[64];
                memcpy(sorted, ring, W * sizeof(long double));
                qsort(sorted, W, sizeof(long double), cmp_ld);
                audit_check_near(&ctx, "median_qsort", (long double)y, sorted[W / 2u],
                                 AUDIT_TIER_A_REL, AUDIT_TIER_A_ABS_ZERO);
            }
        }
        temsys_real_t y_nan = 0;
        audit_record(&ctx, flt_median_process_scalar(h, audit_make_qnan(), &y_nan) == TEMSYS_ERR_NON_FINITE,
                     "median_nan_err", "NaN accepted");
        free(buf);
    }

    const size_t bad_w[] = { 0, 1, 2, 4 };
    temsys_real_t b[32];
    for (size_t i = 0; i < 4; ++i) {
        ctx.cases_run++;
        flt_median_storage_t st;
        flt_median_config_t cfg = { .dim = 1, .window_size = bad_w[i], .memory_buffer = b };
        flt_median_handle_t h = NULL;
        audit_record(&ctx, flt_median_init(&st, &cfg, &h) == TEMSYS_ERR_INVALID_ARG, "median_bad_win", "accepted");
    }

    audit_ctx_summary(&ctx);
    return ctx.checks_failed;
}

/* ==================== 7. flt_biquad ==================== */
static uint64_t audit_flt_biquad(void)
{
    audit_ctx_t ctx;
    audit_ctx_init(&ctx, "flt_biquad");
    const double fs = 1000.0;
    const double fc = 100.0;
    const double K = tan(3.14159265358979323846 * fc / fs);
    const double qs[2] = { 0.541196100146197, 1.3065629648763766 };
    flt_biquad_section_t secs[2];
    long double b0[2], b1[2], b2[2], a1[2], a2[2];
    for (int s = 0; s < 2; ++s) {
        double norm = 1.0 / (1.0 + K / qs[s] + K * K);
        secs[s].b0 = (temsys_real_t)(K * K * norm);
        secs[s].b1 = (temsys_real_t)(2.0 * K * K * norm);
        secs[s].b2 = (temsys_real_t)(K * K * norm);
        secs[s].a1 = (temsys_real_t)(2.0 * (K * K - 1.0) * norm);
        secs[s].a2 = (temsys_real_t)((1.0 - K / qs[s] + K * K) * norm);
        b0[s] = (long double)secs[s].b0; b1[s] = (long double)secs[s].b1; b2[s] = (long double)secs[s].b2;
        a1[s] = (long double)secs[s].a1; a2[s] = (long double)secs[s].a2;
    }

    flt_biquad_storage_t st;
    temsys_real_t buf[FLT_BIQUAD_BUFFER_SIZE(1, 2)];
    flt_biquad_config_t cfg = { .dim = 1, .num_sections = 2, .sections = secs, .memory_buffer = buf };
    flt_biquad_handle_t h = NULL;
    ctx.cases_run++;
    audit_record(&ctx, flt_biquad_init(&st, &cfg, &h) == TEMSYS_OK, "biquad_init", "init failed");

    long double z1[2] = { 0 }, z2[2] = { 0 };
    for (int k = 0; k < 500; ++k) {
        ctx.cases_run++;
        temsys_real_t x = (k == 0) ? (temsys_real_t)1.0
                                   : (temsys_real_t)(sin(2.0 * 3.14159265358979323846 * 25.0 * k / fs) +
                                                     sin(2.0 * 3.14159265358979323846 * 300.0 * k / fs));
        temsys_real_t y = 0;
        audit_record(&ctx, flt_biquad_process_scalar(h, x, &y) == TEMSYS_OK, "biquad_step", "step failed");
        long double sig = (long double)x;
        for (int s = 0; s < 2; ++s) {
            long double out_s = b0[s] * sig + z1[s];
            z1[s] = b1[s] * sig - a1[s] * out_s + z2[s];
            z2[s] = b2[s] * sig - a2[s] * out_s;
            sig = out_s;
        }
        audit_check_near(&ctx, "biquad_4th_oracle", (long double)y, sig,
                         AUDIT_TIER_A_REL * 20.0L, AUDIT_TIER_A_ABS_ZERO * 20.0L);
    }

    /* Unstable pole check (a2 = 1.5 -> poles outside unit circle) */
    ctx.cases_run++;
    flt_biquad_section_t bad_sec = { 1, 0, 0, 0, (temsys_real_t)1.5 };
    flt_biquad_config_t bad_cfg = { .dim = 1, .num_sections = 1, .sections = &bad_sec, .memory_buffer = buf };
    audit_record(&ctx, flt_biquad_init(&st, &bad_cfg, &h) == TEMSYS_ERR_INVALID_ARG,
                 "biquad_unstable_poles_rejected", "flt_biquad accepted unstable poles (a2=1.5)");

    audit_ctx_summary(&ctx);
    return ctx.checks_failed;
}

/* ==================== 8. flt_notch ==================== */
static uint64_t audit_flt_notch(void)
{
    audit_ctx_t ctx;
    audit_ctx_init(&ctx, "flt_notch");
    const double fs = 1000.0;
    const double f0s[] = { 10.0, 50.0, 60.0, 150.0, 350.0, 450.0 };
    const double qs_n[] = { 1.0, 5.0, 20.0 };

    for (size_t fi = 0; fi < 6; ++fi) {
        for (size_t qi = 0; qi < 3; ++qi) {
            ctx.cases_run++;
            flt_notch_storage_t nst;
            temsys_real_t nbuf[FLT_NOTCH_BUFFER_SIZE(1)];
            flt_notch_config_t ncfg = { .dim = 1, .sample_rate_hz = (temsys_real_t)fs,
                                        .center_freq_hz = (temsys_real_t)f0s[fi],
                                        .q_factor = (temsys_real_t)qs_n[qi], .memory_buffer = nbuf };
            flt_notch_handle_t nh = NULL;
            audit_record(&ctx, flt_notch_init(&nst, &ncfg, &nh) == TEMSYS_OK, "notch_init", "init failed");

            long double peak = 0.0L;
            const int N_est = (int)(40.0 * qs_n[qi] * fs / f0s[fi]) + 2000;
            const int N_total = (N_est < 25000) ? N_est : 25000;
            for (int k = 0; k < N_total; ++k) {
                temsys_real_t x = (temsys_real_t)sin(2.0 * 3.14159265358979323846 * f0s[fi] * k / fs);
                temsys_real_t y = 0;
                flt_notch_process_scalar(nh, x, &y);
                if (k >= N_total - 400 && fabsl((long double)y) > peak) peak = fabsl((long double)y);
            }
            char detail[128];
            snprintf(detail, sizeof(detail), "f0=%.1f Q=%.1f residual peak=%.3Le", f0s[fi], qs_n[qi], peak);
            audit_record(&ctx, peak < (TEMSYS_USE_DOUBLE ? 1e-3L : 1e-2L), "notch_depth_at_f0", detail);

            flt_notch_reset(nh);
            temsys_real_t ydc = 0;
            for (int k = 0; k < 4000; ++k) flt_notch_process_scalar(nh, (temsys_real_t)1.0, &ydc);
            audit_check_near(&ctx, "notch_dc_unity", (long double)ydc, 1.0L,
                             TEMSYS_USE_DOUBLE ? 1e-3L : 5e-3L, 1e-3L);
        }
    }

    ctx.cases_run++;
    flt_notch_storage_t nst;
    temsys_real_t nbuf[FLT_NOTCH_BUFFER_SIZE(1)];
    flt_notch_config_t bad_n = { .dim = 1, .sample_rate_hz = 1000, .center_freq_hz = 500, .q_factor = 5, .memory_buffer = nbuf };
    flt_notch_handle_t nh = NULL;
    audit_record(&ctx, flt_notch_init(&nst, &bad_n, &nh) == TEMSYS_ERR_INVALID_ARG, "notch_nyquist", "f0=fs/2 accepted");

    audit_ctx_summary(&ctx);
    return ctx.checks_failed;
}

/* ==================== 9. flt_complementary ==================== */
static uint64_t audit_flt_complementary(void)
{
    audit_ctx_t ctx;
    audit_ctx_init(&ctx, "flt_complementary");
    flt_complementary_storage_t cst;
    temsys_real_t cbuf[FLT_COMPLEMENTARY_BUFFER_SIZE(1)];
    const temsys_real_t dt = (temsys_real_t)0.01;
    flt_complementary_config_t ccfg = { .dim = 1, .mode = FLT_COMPLEMENTARY_MODE_INTEGRATE,
                                        .sample_period_s = dt, .alpha = 0,
                                        .time_constant_s = (temsys_real_t)0.5, .memory_buffer = cbuf };
    flt_complementary_handle_t ch = NULL;
    ctx.cases_run++;
    audit_record(&ctx, flt_complementary_init(&cst, &ccfg, &ch) == TEMSYS_OK, "comp_init", "init failed");

    long double alpha = 0.5L / (0.5L + (long double)dt);
    long double y_ref = 0.0L;
    for (int k = 0; k < 500; ++k) {
        ctx.cases_run++;
        temsys_real_t slow = (temsys_real_t)(0.5 * sin(0.02 * k));
        temsys_real_t fast = (temsys_real_t)(0.5 * 2.0 * cos(0.02 * k));
        temsys_real_t y = 0;
        audit_record(&ctx, flt_complementary_process_scalar(ch, slow, fast, &y) == TEMSYS_OK, "comp_step", "step failed");
        y_ref = (k == 0) ? (long double)slow
                         : (alpha * (y_ref + (long double)fast * (long double)dt) + (1.0L - alpha) * (long double)slow);
        audit_check_near(&ctx, "comp_oracle", (long double)y, y_ref,
                         AUDIT_TIER_A_REL * 10.0L, AUDIT_TIER_A_ABS_ZERO * 10.0L);
    }

    audit_ctx_summary(&ctx);
    return ctx.checks_failed;
}

/* ==================== 10. flt_diff ==================== */
static uint64_t audit_flt_diff(void)
{
    audit_ctx_t ctx;
    audit_ctx_init(&ctx, "flt_diff");
    const temsys_real_t dt = (temsys_real_t)0.01;
    const double taus[] = { 0.0, 0.005, 0.05, 0.5 };

    for (size_t ti = 0; ti < 4; ++ti) {
        ctx.cases_run++;
        flt_diff_storage_t dst;
        temsys_real_t dbuf[FLT_DIFF_BUFFER_SIZE(1)];
        flt_diff_config_t dcfg = { .dim = 1, .sample_period_s = dt,
                                   .filter_tau_s = (temsys_real_t)taus[ti], .memory_buffer = dbuf };
        flt_diff_handle_t dh = NULL;
        audit_record(&ctx, flt_diff_init(&dst, &dcfg, &dh) == TEMSYS_OK, "diff_init", "init failed");

        long double tau_l = (long double)(temsys_real_t)taus[ti];
        long double a_l = tau_l / (tau_l + (long double)dt);
        long double b_l = 1.0L / (tau_l + (long double)dt);
        long double d_ref = 0.0L, x_prev = 0.0L;
        for (int k = 0; k < 400; ++k) {
            temsys_real_t x = (temsys_real_t)(3.5 * k * (double)dt + 1.2);
            temsys_real_t d_out = 0;
            audit_record(&ctx, flt_diff_process_scalar(dh, x, &d_out) == TEMSYS_OK, "diff_step", "step failed");
            d_ref = (k == 0) ? 0.0L : (a_l * d_ref + b_l * ((long double)x - x_prev));
            x_prev = (long double)x;
            audit_check_near(&ctx, "diff_oracle", (long double)d_out, d_ref,
                             AUDIT_TIER_A_REL * 20.0L, AUDIT_TIER_A_ABS_ZERO * 50.0L);
        }
        temsys_real_t d_end = 0;
        flt_diff_process_scalar(dh, (temsys_real_t)(3.5 * 400 * (double)dt + 1.2), &d_end);
        audit_check_near(&ctx, "diff_ramp_slope", (long double)d_end, 3.5L, 2e-2L, 2e-2L);
    }

    audit_ctx_summary(&ctx);
    return ctx.checks_failed;
}

/* ==================== 11. Soak (10^6 steps) & Adversarial Fuzz ==================== */
static uint64_t audit_stage2_soak_and_fuzz(void)
{
    audit_ctx_t ctx;
    audit_ctx_init(&ctx, "stage2_soak_fuzz");

    flt_biquad_storage_t bq_st;
    temsys_real_t bq_buf[FLT_BIQUAD_BUFFER_SIZE(1, 1)];
    flt_biquad_section_t sec = { (temsys_real_t)0.067455273889, (temsys_real_t)0.134910547778,
                                 (temsys_real_t)0.067455273889, (temsys_real_t)-1.14298050254,
                                 (temsys_real_t)0.412801598096 };
    flt_biquad_config_t bq_cfg = { .dim = 1, .num_sections = 1, .sections = &sec, .memory_buffer = bq_buf };
    flt_biquad_handle_t bq = NULL;
    flt_biquad_init(&bq_st, &bq_cfg, &bq);

    flt_notch_storage_t n_st;
    temsys_real_t n_buf[FLT_NOTCH_BUFFER_SIZE(1)];
    flt_notch_config_t n_cfg = { .dim = 1, .sample_rate_hz = 1000, .center_freq_hz = 60, .q_factor = 10, .memory_buffer = n_buf };
    flt_notch_handle_t nh = NULL;
    flt_notch_init(&n_st, &n_cfg, &nh);

    audit_rng_t rng = { 0x50A40001ULL };
    bool all_finite = true;
    temsys_real_t yb = 0, yn = 0;
    ctx.cases_run++;
    for (int k = 0; k < 1000000; ++k) {
        temsys_real_t x = (k < 900000) ? (temsys_real_t)audit_rng_uniform(&rng, -1.0, 1.0) : (temsys_real_t)0.0;
        flt_biquad_process_scalar(bq, x, &yb);
        flt_notch_process_scalar(nh, x, &yn);
        if (!isfinite((double)yb) || !isfinite((double)yn)) {
            all_finite = false;
            break;
        }
    }
    audit_record(&ctx, all_finite, "soak_1M_finite", "non-finite drift during 1M soak");

    const temsys_real_t corners[8] = {
        audit_make_qnan(), audit_make_inf(false), audit_make_inf(true),
        AUDIT_SUBNORMAL_VAL, audit_make_neg_zero(), (temsys_real_t)0.0,
        (temsys_real_t)1e20, (temsys_real_t)-1e20
    };
    flt_ema_storage_t ema_st;
    temsys_real_t ema_buf[FLT_EMA_BUFFER_SIZE(1)];
    flt_ema_config_t ema_cfg = FLT_EMA_CONFIG_DEFAULT(1, (temsys_real_t)0.2, ema_buf);
    flt_ema_handle_t ema = NULL;
    flt_ema_init(&ema_st, &ema_cfg, &ema);

    flt_diff_storage_t d_st;
    temsys_real_t d_buf[FLT_DIFF_BUFFER_SIZE(1)];
    flt_diff_config_t d_cfg = { .dim = 1, .sample_period_s = (temsys_real_t)0.01,
                                .filter_tau_s = (temsys_real_t)0.05, .memory_buffer = d_buf };
    flt_diff_handle_t dh = NULL;
    flt_diff_init(&d_st, &d_cfg, &dh);

    bool fuzz_ok = true;
    for (int i = 0; i < 20000; ++i) {
        ctx.cases_run++;
        temsys_real_t v = (audit_rng_u64(&rng) & 3u)
                              ? (temsys_real_t)audit_rng_uniform(&rng, -100.0, 100.0)
                              : corners[audit_rng_u64(&rng) & 7u];
        temsys_real_t out = 0;
        if (flt_ema_process_scalar(ema, v, &out) == TEMSYS_OK && !isfinite((double)out)) fuzz_ok = false;
        if (flt_biquad_process_scalar(bq, v, &out) == TEMSYS_OK && !isfinite((double)out)) fuzz_ok = false;
        if (flt_diff_process_scalar(dh, v, &out) == TEMSYS_OK && !isfinite((double)out)) fuzz_ok = false;
        if ((i % 2500) == 0) {
            flt_ema_reset(ema);
            flt_biquad_reset(bq);
            flt_diff_reset(dh);
        }
    }
    audit_record(&ctx, fuzz_ok, "fuzz_20k_no_nan_leak", "TEMSYS_OK emitted non-finite output");

    audit_ctx_summary(&ctx);
    return ctx.checks_failed;
}

int main(void)
{
    uint64_t total_fail = 0;
    total_fail += audit_sig_utils();
    total_fail += audit_sig_spectral();

    audit_heap_trap_arm();
    total_fail += audit_flt_ema();
    total_fail += audit_flt_lpf();
    total_fail += audit_flt_abg();
    total_fail += audit_flt_biquad();
    total_fail += audit_flt_notch();
    total_fail += audit_flt_complementary();
    total_fail += audit_flt_diff();
    total_fail += audit_stage2_soak_and_fuzz();
    audit_heap_trap_disarm();

    if (audit_heap_trap_count() != 0ULL) {
        fprintf(stdout, "[FAIL] stage2 heap trap violations: %llu\n", (unsigned long long)audit_heap_trap_count());
        total_fail++;
    }
    total_fail += audit_flt_median();

    return (total_fail == 0ULL) ? 0 : 1;
}
