#define _POSIX_C_SOURCE 200809L

#include "audit_common.h"
#include "att_madgwick.h"
#include "att_mahony.h"
#include "ctrl_dtc.h"
#include "ctrl_imc.h"
#include "ctrl_leadlag.h"
#include "ctrl_onoff.h"
#include "ctrl_pid.h"
#include "ctrl_ramp.h"
#include "flt_abg.h"
#include "flt_biquad.h"
#include "flt_complementary.h"
#include "flt_diff.h"
#include "flt_ema.h"
#include "flt_lpf.h"
#include "flt_median.h"
#include "flt_notch.h"
#include "obs_ekf.h"
#include "obs_kalman.h"
#include "sig_spectral.h"
#include "sig_utils.h"

#include <time.h>

static uint64_t now_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC_RAW, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}

static int cmp_u64(const void *a, const void *b)
{
    uint64_t x = *(const uint64_t *)a;
    uint64_t y = *(const uint64_t *)b;
    return (x > y) - (x < y);
}

#define N_SAMPLES 20000
#define BATCH_STEPS 64

static void report_lat(const char *name, const char *mode, uint64_t *samples, size_t n, uint64_t checksum_bits)
{
    qsort(samples, n, sizeof(uint64_t), cmp_u64);
    double p50 = (double)samples[n / 2] / (double)BATCH_STEPS;
    double p95 = (double)samples[(n * 95) / 100] / (double)BATCH_STEPS;
    double p99 = (double)samples[(n * 99) / 100] / (double)BATCH_STEPS;
    double p999 = (double)samples[(n * 999) / 1000] / (double)BATCH_STEPS;
    double pmax = (double)samples[n - 1] / (double)BATCH_STEPS;
    fprintf(stdout,
            "BENCH|%-20s|%-10s|p50=%7.2f|p95=%7.2f|p99=%7.2f|p999=%8.2f|max=%9.2f|cksum=%016llx\n",
            name, mode, p50, p95, p99, p999, pmax, (unsigned long long)checksum_bits);
}

static uint64_t real_bits(temsys_real_t v)
{
    uint64_t b = 0;
    memcpy(&b, &v, sizeof(v));
    return b;
}

static temsys_status_t bench_ekf_pred(const temsys_real_t *x, const temsys_real_t *u,
                                      temsys_real_t dt_s, temsys_real_t *ox,
                                      temsys_real_t *of, void *ctx)
{
    (void)u; (void)ctx;
    memset(of, 0, sizeof(temsys_real_t) * 16u);
    of[0] = of[5] = of[10] = of[15] = (temsys_real_t)1.0;
    of[1] = of[11] = dt_s;
    ox[0] = x[0] + x[1] * dt_s; ox[1] = x[1];
    ox[2] = x[2] + x[3] * dt_s; ox[3] = x[3];
    return TEMSYS_OK;
}

static temsys_status_t bench_ekf_meas(const temsys_real_t *x, temsys_real_t *oh,
                                      temsys_real_t *ohr, void *ctx)
{
    (void)ctx;
    temsys_real_t r = TEMSYS_SQRT(x[0] * x[0] + x[2] * x[2]);
    *oh = r;
    ohr[0] = x[0] / r; ohr[1] = 0; ohr[2] = x[2] / r; ohr[3] = 0;
    return TEMSYS_OK;
}

int main(void)
{
    uint64_t *lat = (uint64_t *)malloc(N_SAMPLES * sizeof(uint64_t));
    if (!lat) return 1;

    /* 1. flt_ema (normal vs subnormal) */
    {
        flt_ema_storage_t st;
        temsys_real_t buf[FLT_EMA_BUFFER_SIZE(1)];
        flt_ema_config_t cfg = FLT_EMA_CONFIG_DEFAULT(1, (temsys_real_t)0.1, buf);
        flt_ema_handle_t h = NULL;
        flt_ema_init(&st, &cfg, &h);
        temsys_real_t y = 0;
        for (int w = 0; w < 1000; ++w) flt_ema_process_scalar(h, (temsys_real_t)1.0, &y);
        for (size_t i = 0; i < N_SAMPLES; ++i) {
            uint64_t t0 = now_ns();
            for (int b = 0; b < BATCH_STEPS; ++b) flt_ema_process_scalar(h, (temsys_real_t)(1.0 + 0.001 * b), &y);
            lat[i] = now_ns() - t0;
        }
        report_lat("flt_ema", "normal", lat, N_SAMPLES, real_bits(y));

        flt_ema_reset(h);
        for (size_t i = 0; i < N_SAMPLES; ++i) {
            uint64_t t0 = now_ns();
            for (int b = 0; b < BATCH_STEPS; ++b) flt_ema_process_scalar(h, AUDIT_SUBNORMAL_VAL, &y);
            lat[i] = now_ns() - t0;
        }
        report_lat("flt_ema", "subnormal", lat, N_SAMPLES, real_bits(y));
    }

    /* 2. flt_biquad 2-section (normal vs subnormal) */
    {
        flt_biquad_storage_t st;
        temsys_real_t buf[FLT_BIQUAD_BUFFER_SIZE(1, 2)];
        flt_biquad_section_t secs[2] = {
            { (temsys_real_t)0.067455, (temsys_real_t)0.13491, (temsys_real_t)0.067455, (temsys_real_t)-1.14298, (temsys_real_t)0.41280 },
            { (temsys_real_t)0.067455, (temsys_real_t)0.13491, (temsys_real_t)0.067455, (temsys_real_t)-1.14298, (temsys_real_t)0.41280 }
        };
        flt_biquad_config_t cfg = { .dim = 1, .num_sections = 2, .sections = secs, .memory_buffer = buf };
        flt_biquad_handle_t h = NULL;
        flt_biquad_init(&st, &cfg, &h);
        temsys_real_t y = 0;
        for (size_t i = 0; i < N_SAMPLES; ++i) {
            uint64_t t0 = now_ns();
            for (int b = 0; b < BATCH_STEPS; ++b) flt_biquad_process_scalar(h, (temsys_real_t)(1.0 + 0.001 * b), &y);
            lat[i] = now_ns() - t0;
        }
        report_lat("flt_biquad_2s", "normal", lat, N_SAMPLES, real_bits(y));

        flt_biquad_reset(h);
        for (size_t i = 0; i < N_SAMPLES; ++i) {
            uint64_t t0 = now_ns();
            for (int b = 0; b < BATCH_STEPS; ++b) flt_biquad_process_scalar(h, AUDIT_SUBNORMAL_VAL, &y);
            lat[i] = now_ns() - t0;
        }
        report_lat("flt_biquad_2s", "subnormal", lat, N_SAMPLES, real_bits(y));
    }

    /* 3. flt_notch */
    {
        flt_notch_storage_t st;
        temsys_real_t buf[FLT_NOTCH_BUFFER_SIZE(1)];
        flt_notch_config_t cfg = { .dim = 1, .sample_rate_hz = 1000, .center_freq_hz = 60, .q_factor = 10, .memory_buffer = buf };
        flt_notch_handle_t h = NULL;
        flt_notch_init(&st, &cfg, &h);
        temsys_real_t y = 0;
        for (size_t i = 0; i < N_SAMPLES; ++i) {
            uint64_t t0 = now_ns();
            for (int b = 0; b < BATCH_STEPS; ++b) flt_notch_process_scalar(h, (temsys_real_t)(1.0 + 0.001 * b), &y);
            lat[i] = now_ns() - t0;
        }
        report_lat("flt_notch", "normal", lat, N_SAMPLES, real_bits(y));
    }

    /* 4. flt_median (W=9) */
    {
        flt_median_storage_t st;
        temsys_real_t buf[FLT_MEDIAN_BUFFER_SIZE(1, 9)];
        flt_median_config_t cfg = { .dim = 1, .window_size = 9, .memory_buffer = buf };
        flt_median_handle_t h = NULL;
        flt_median_init(&st, &cfg, &h);
        temsys_real_t y = 0;
        for (size_t i = 0; i < N_SAMPLES; ++i) {
            uint64_t t0 = now_ns();
            for (int b = 0; b < BATCH_STEPS; ++b) flt_median_process_scalar(h, (temsys_real_t)((b * 7) % 13), &y);
            lat[i] = now_ns() - t0;
        }
        report_lat("flt_median_w9", "normal", lat, N_SAMPLES, real_bits(y));
    }

    /* 5. obs_kalman (CA 3-state predict + update) */
    {
        obs_kalman_storage_t st;
        obs_kalman_config_t cfg = { .model = OBS_KALMAN_MODEL_CA, .process_noise = (temsys_real_t)0.1,
                                    .initial_cov = (temsys_real_t)1.0, .gate_sigma = (temsys_real_t)0.0 };
        obs_kalman_handle_t h = NULL;
        obs_kalman_init(&st, &cfg, &h);
        temsys_real_t x[3] = { 0 };
        for (size_t i = 0; i < N_SAMPLES; ++i) {
            uint64_t t0 = now_ns();
            for (int b = 0; b < BATCH_STEPS; ++b) {
                obs_kalman_predict(h, (temsys_real_t)0.01);
                obs_kalman_update(h, (temsys_real_t)(0.1 * b), (temsys_real_t)0.05);
            }
            lat[i] = now_ns() - t0;
        }
        obs_kalman_get_state(h, x);
        report_lat("obs_kalman_ca", "normal", lat, N_SAMPLES, real_bits(x[0]));
    }

    /* 6. att_madgwick 9-DOF */
    {
        att_madgwick_storage_t st;
        att_madgwick_config_t cfg = ATT_MADGWICK_CONFIG_DEFAULT((temsys_real_t)0.005);
        att_madgwick_handle_t h = NULL;
        att_madgwick_init(&st, &cfg, &h);
        for (size_t i = 0; i < N_SAMPLES; ++i) {
            uint64_t t0 = now_ns();
            for (int b = 0; b < BATCH_STEPS; ++b) {
                att_madgwick_update_9dof(h, (temsys_real_t)0.01, (temsys_real_t)-0.02, (temsys_real_t)0.005,
                                         (temsys_real_t)0.1, (temsys_real_t)0.05, (temsys_real_t)9.8,
                                         (temsys_real_t)25.0, (temsys_real_t)2.0, (temsys_real_t)40.0);
            }
            lat[i] = now_ns() - t0;
        }
        att_quat_t q;
        att_madgwick_get_quaternion(h, &q);
        report_lat("att_madgwick_9dof", "normal", lat, N_SAMPLES, real_bits(q.q0) ^ real_bits(q.q1));
    }

    /* 7. att_mahony 9-DOF */
    {
        att_mahony_storage_t st;
        att_mahony_config_t cfg = { .sample_period_s = (temsys_real_t)0.005, .kp = (temsys_real_t)1.0, .ki = (temsys_real_t)0.05 };
        att_mahony_handle_t h = NULL;
        att_mahony_init(&st, &cfg, &h);
        for (size_t i = 0; i < N_SAMPLES; ++i) {
            uint64_t t0 = now_ns();
            for (int b = 0; b < BATCH_STEPS; ++b) {
                att_mahony_update_9dof(h, (temsys_real_t)0.01, (temsys_real_t)-0.02, (temsys_real_t)0.005,
                                       (temsys_real_t)0.1, (temsys_real_t)0.05, (temsys_real_t)9.8,
                                       (temsys_real_t)25.0, (temsys_real_t)2.0, (temsys_real_t)40.0);
            }
            lat[i] = now_ns() - t0;
        }
        att_quat_t q;
        att_mahony_get_quaternion(h, &q);
        report_lat("att_mahony_9dof", "normal", lat, N_SAMPLES, real_bits(q.q0) ^ real_bits(q.q1));
    }

    /* 8. ctrl_pid */
    {
        ctrl_pid_storage_t st;
        temsys_real_t buf[CTRL_PID_BUFFER_SIZE(1)];
        ctrl_pid_config_t cfg = CTRL_PID_CONFIG_DEFAULT(1, (temsys_real_t)0.01, (temsys_real_t)2.0,
                                                        (temsys_real_t)0.5, (temsys_real_t)0.1, buf);
        cfg.out_min = (temsys_real_t)-10.0; cfg.out_max = (temsys_real_t)10.0;
        ctrl_pid_handle_t h = NULL;
        ctrl_pid_init(&st, &cfg, &h);
        temsys_real_t u = 0;
        for (size_t i = 0; i < N_SAMPLES; ++i) {
            uint64_t t0 = now_ns();
            for (int b = 0; b < BATCH_STEPS; ++b) {
                ctrl_pid_process_scalar(h, (temsys_real_t)1.0, (temsys_real_t)(0.5 + 0.001 * b), 0, NULL, &u);
            }
            lat[i] = now_ns() - t0;
        }
        report_lat("ctrl_pid", "normal", lat, N_SAMPLES, real_bits(u));
    }

    /* 9. ctrl_imc */
    {
        ctrl_imc_storage_t st;
        temsys_real_t buf[CTRL_IMC_BUFFER_SIZE(1)];
        ctrl_imc_config_t cfg = CTRL_IMC_CONFIG_DEFAULT(1, (temsys_real_t)0.01, (temsys_real_t)2.0,
                                                        (temsys_real_t)0.5, (temsys_real_t)0.2, buf);
        ctrl_imc_handle_t h = NULL;
        ctrl_imc_init(&st, &cfg, &h);
        temsys_real_t u = 0;
        for (size_t i = 0; i < N_SAMPLES; ++i) {
            uint64_t t0 = now_ns();
            for (int b = 0; b < BATCH_STEPS; ++b) {
                ctrl_imc_process_scalar(h, (temsys_real_t)1.0, (temsys_real_t)(0.5 + 0.001 * b), &u);
            }
            lat[i] = now_ns() - t0;
        }
        report_lat("ctrl_imc", "normal", lat, N_SAMPLES, real_bits(u));
    }

    /* 10. sig_spectral RFFT-256 */
    {
        temsys_real_t work[SIG_SPECTRAL_RFFT_BUFFER_SIZE(256)];
        temsys_real_t x[256], mag[129];
        for (int k = 0; k < 256; ++k) x[k] = (temsys_real_t)sin(0.1 * k);
        sig_spectral_rfft_t rfft;
        sig_spectral_rfft_init(&rfft, 256, true, work);
        const size_t n_fft = 2000;
        for (size_t i = 0; i < n_fft; ++i) {
            uint64_t t0 = now_ns();
            sig_spectral_rfft_compute(&rfft, x, mag);
            lat[i] = (now_ns() - t0) * BATCH_STEPS; /* scale so report_lat divides cleanly */
        }
        report_lat("sig_rfft_256", "normal", lat, n_fft, real_bits(mag[4]));
    }

    /* 11. obs_ekf 4-state predict + scalar update */
    {
        obs_ekf_storage_t st;
        obs_ekf_config_t cfg;
        memset(&cfg, 0, sizeof(cfg));
        cfg.dim = 4u;
        cfg.predict_fn = bench_ekf_pred;
        cfg.process_noise_std_scalar = (temsys_real_t)0.05;
        cfg.initial_std_scalar = (temsys_real_t)1.0;
        obs_ekf_handle_t h = NULL;
        obs_ekf_init(&st, &cfg, &h);
        temsys_real_t x0[4] = { 10.0f, 1.0f, 5.0f, -0.5f };
        obs_ekf_set_state(h, x0);
        for (size_t i = 0; i < N_SAMPLES; ++i) {
            uint64_t t0 = now_ns();
            for (int b = 0; b < BATCH_STEPS; ++b) {
                obs_ekf_predict(h, NULL, (temsys_real_t)0.01);
                obs_ekf_update_scalar(h, (temsys_real_t)11.2, (temsys_real_t)0.1, bench_ekf_meas, NULL);
            }
            lat[i] = now_ns() - t0;
        }
        temsys_real_t xo[4];
        obs_ekf_get_state(h, xo);
        report_lat("obs_ekf_4d", "normal", lat, N_SAMPLES, real_bits(xo[0]));
    }

    free(lat);
    return 0;
}
