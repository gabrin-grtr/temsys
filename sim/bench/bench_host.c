/**
 * @file bench_host.c
 * @brief Host latency and static-footprint benchmark suite for Temsys modules.
 */

#define _POSIX_C_SOURCE 200809L

#include <stdio.h>
#include <stdlib.h>
#include <time.h>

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
#include "obs_kalman.h"
#include "sig_spectral.h"

#define BENCH_OUTER 1000u
#define BENCH_INNER 100u

static double now_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ((double)ts.tv_sec * 1e9) + (double)ts.tv_nsec;
}

static int cmp_double(const void *a, const void *b)
{
    const double da = *(const double *)a;
    const double db = *(const double *)b;
    return (da > db) - (da < db);
}

static void report_bench(const char *name, size_t storage_bytes, size_t buf_elems, double *samples)
{
    qsort(samples, BENCH_OUTER, sizeof(double), cmp_double);
    const double p50 = samples[BENCH_OUTER / 2u];
    const double p95 = samples[(BENCH_OUTER * 95u) / 100u];
    const double p99 = samples[(BENCH_OUTER * 99u) / 100u];
    printf("%-18s storage=%3zu B  buf=%3zu elems  p50=%6.1f ns  p95=%6.1f ns  p99=%6.1f ns\n",
           name, storage_bytes, buf_elems, p50, p95, p99);
}

int main(void)
{
    double *samples = (double *)calloc(BENCH_OUTER, sizeof(double));
    if (samples == NULL) {
        fprintf(stderr, "Allocation failed\n");
        return 1;
    }

    printf("Temsys Host Benchmark (%u x %u ops, real=%zu B, safety=%d, diag=%d)\n",
           BENCH_OUTER, BENCH_INNER, sizeof(temsys_real_t), TEMSYS_ENABLE_SAFETY_CHECKS, TEMSYS_ENABLE_DIAGNOSTICS);

    /* flt_lpf */
    {
        flt_lpf_storage_t st;
        temsys_real_t buf[FLT_LPF_BUFFER_SIZE(1)];
        flt_lpf_handle_t h = NULL;
        flt_lpf_config_t cfg = FLT_LPF_CONFIG_DEFAULT(1u, 0.2f, buf);
        flt_lpf_init(&st, &cfg, &h);
        temsys_real_t out = 0;
        for (size_t i = 0u; i < BENCH_OUTER; ++i) {
            const double t0 = now_ns();
            for (size_t j = 0u; j < BENCH_INNER; ++j) {
                (void)flt_lpf_process_scalar(h, (temsys_real_t)j, &out);
            }
            samples[i] = (now_ns() - t0) / (double)BENCH_INNER;
        }
        report_bench("flt_lpf", sizeof(st), FLT_LPF_BUFFER_SIZE(1), samples);
        flt_lpf_deinit(h);
    }

    /* flt_abg */
    {
        flt_abg_storage_t st;
        temsys_real_t buf[FLT_ABG_BUFFER_SIZE(1)];
        flt_abg_handle_t h = NULL;
        flt_abg_config_t cfg = FLT_ABG_CONFIG_DEFAULT(1u, 0.01f, 0.2f, 0.02f, 0.001f, buf);
        flt_abg_init(&st, &cfg, &h);
        flt_abg_output_scalar_t out;
        for (size_t i = 0u; i < BENCH_OUTER; ++i) {
            const double t0 = now_ns();
            for (size_t j = 0u; j < BENCH_INNER; ++j) {
                (void)flt_abg_process_scalar(h, (temsys_real_t)j, &out);
            }
            samples[i] = (now_ns() - t0) / (double)BENCH_INNER;
        }
        report_bench("flt_abg", sizeof(st), FLT_ABG_BUFFER_SIZE(1), samples);
        flt_abg_deinit(h);
    }

    /* flt_median (window=5) */
    {
        flt_median_storage_t st;
        temsys_real_t buf[FLT_MEDIAN_BUFFER_SIZE(1, 5)];
        flt_median_handle_t h = NULL;
        flt_median_config_t cfg = { .dim = 1u, .window_size = 5u, .memory_buffer = buf };
        flt_median_init(&st, &cfg, &h);
        temsys_real_t out = 0;
        for (size_t i = 0u; i < BENCH_OUTER; ++i) {
            const double t0 = now_ns();
            for (size_t j = 0u; j < BENCH_INNER; ++j) {
                (void)flt_median_process_scalar(h, (temsys_real_t)(j & 15u), &out);
            }
            samples[i] = (now_ns() - t0) / (double)BENCH_INNER;
        }
        report_bench("flt_median(w=5)", sizeof(st), FLT_MEDIAN_BUFFER_SIZE(1, 5), samples);
        flt_median_deinit(h);
    }

    /* flt_biquad (2 sections) */
    {
        flt_biquad_storage_t st;
        temsys_real_t buf[FLT_BIQUAD_BUFFER_SIZE(1, 2)];
        const flt_biquad_section_t secs[2] = {
            { .b0 = (temsys_real_t)0.2, .b1 = (temsys_real_t)0.4, .b2 = (temsys_real_t)0.2, .a1 = (temsys_real_t)-0.3, .a2 = (temsys_real_t)0.1 },
            { .b0 = (temsys_real_t)0.2, .b1 = (temsys_real_t)0.4, .b2 = (temsys_real_t)0.2, .a1 = (temsys_real_t)-0.3, .a2 = (temsys_real_t)0.1 }
        };
        flt_biquad_handle_t h = NULL;
        flt_biquad_config_t cfg = { .dim = 1u, .num_sections = 2u, .sections = secs, .memory_buffer = buf };
        flt_biquad_init(&st, &cfg, &h);
        temsys_real_t out = 0;
        for (size_t i = 0u; i < BENCH_OUTER; ++i) {
            const double t0 = now_ns();
            for (size_t j = 0u; j < BENCH_INNER; ++j) {
                (void)flt_biquad_process_scalar(h, (temsys_real_t)1.0, &out);
            }
            samples[i] = (now_ns() - t0) / (double)BENCH_INNER;
        }
        report_bench("flt_biquad(s=2)", sizeof(st), FLT_BIQUAD_BUFFER_SIZE(1, 2), samples);
        flt_biquad_deinit(h);
    }

    /* flt_notch */
    {
        flt_notch_storage_t st;
        temsys_real_t buf[FLT_NOTCH_BUFFER_SIZE(1)];
        flt_notch_handle_t h = NULL;
        flt_notch_config_t cfg = {
            .dim = 1u,
            .sample_rate_hz = (temsys_real_t)1000.0,
            .center_freq_hz = (temsys_real_t)60.0,
            .q_factor = (temsys_real_t)5.0,
            .memory_buffer = buf
        };
        flt_notch_init(&st, &cfg, &h);
        temsys_real_t out = 0;
        for (size_t i = 0u; i < BENCH_OUTER; ++i) {
            const double t0 = now_ns();
            for (size_t j = 0u; j < BENCH_INNER; ++j) {
                (void)flt_notch_process_scalar(h, (temsys_real_t)1.0, &out);
            }
            samples[i] = (now_ns() - t0) / (double)BENCH_INNER;
        }
        report_bench("flt_notch", sizeof(st), FLT_NOTCH_BUFFER_SIZE(1), samples);
        flt_notch_deinit(h);
    }

    /* obs_kalman (CA) */
    {
        obs_kalman_storage_t st;
        obs_kalman_handle_t h = NULL;
        obs_kalman_config_t cfg = {
            .model = OBS_KALMAN_MODEL_CA,
            .process_noise = (temsys_real_t)0.1,
            .initial_cov = (temsys_real_t)1.0,
            .gate_sigma = (temsys_real_t)5.0
        };
        obs_kalman_init(&st, &cfg, &h);
        for (size_t i = 0u; i < BENCH_OUTER; ++i) {
            const double t0 = now_ns();
            for (size_t j = 0u; j < BENCH_INNER; ++j) {
                (void)obs_kalman_predict(h, (temsys_real_t)0.01);
                (void)obs_kalman_update(h, (temsys_real_t)1.0, (temsys_real_t)0.05);
            }
            samples[i] = (now_ns() - t0) / (double)BENCH_INNER;
        }
        report_bench("obs_kalman(CA)", sizeof(st), 0u, samples);
        obs_kalman_deinit(h);
    }

    /* att_madgwick (6-DOF) */
    {
        att_madgwick_storage_t st;
        att_madgwick_handle_t h = NULL;
        att_madgwick_config_t cfg = ATT_MADGWICK_CONFIG_DEFAULT(0.01f);
        att_madgwick_init(&st, &cfg, &h);
        for (size_t i = 0u; i < BENCH_OUTER; ++i) {
            const double t0 = now_ns();
            for (size_t j = 0u; j < BENCH_INNER; ++j) {
                (void)att_madgwick_update_6dof(h, (temsys_real_t)0.1, (temsys_real_t)-0.05, (temsys_real_t)0.02,
                                               (temsys_real_t)0.0, (temsys_real_t)0.0, (temsys_real_t)1.0);
            }
            samples[i] = (now_ns() - t0) / (double)BENCH_INNER;
        }
        report_bench("att_madgwick(6)", sizeof(st), 0u, samples);
        att_madgwick_deinit(h);
    }

    /* att_mahony (6-DOF) */
    {
        att_mahony_storage_t st;
        att_mahony_handle_t h = NULL;
        att_mahony_config_t cfg = { .sample_period_s = (temsys_real_t)0.01, .kp = (temsys_real_t)1.0, .ki = (temsys_real_t)0.01 };
        att_mahony_init(&st, &cfg, &h);
        for (size_t i = 0u; i < BENCH_OUTER; ++i) {
            const double t0 = now_ns();
            for (size_t j = 0u; j < BENCH_INNER; ++j) {
                (void)att_mahony_update_6dof(h, (temsys_real_t)0.1, (temsys_real_t)-0.05, (temsys_real_t)0.02,
                                             (temsys_real_t)0.0, (temsys_real_t)0.0, (temsys_real_t)1.0);
            }
            samples[i] = (now_ns() - t0) / (double)BENCH_INNER;
        }
        report_bench("att_mahony(6)", sizeof(st), 0u, samples);
        att_mahony_deinit(h);
    }

    /* ctrl_pid */
    {
        ctrl_pid_storage_t st;
        temsys_real_t buf[CTRL_PID_BUFFER_SIZE(1)];
        ctrl_pid_handle_t h = NULL;
        ctrl_pid_config_t cfg = CTRL_PID_CONFIG_DEFAULT(1u, 0.01f, 1.5f, 0.4f, 0.05f, buf);
        ctrl_pid_init(&st, &cfg, &h);
        temsys_real_t u = 0;
        for (size_t i = 0u; i < BENCH_OUTER; ++i) {
            const double t0 = now_ns();
            for (size_t j = 0u; j < BENCH_INNER; ++j) {
                (void)ctrl_pid_process_scalar(h, (temsys_real_t)1.0, (temsys_real_t)0.5, (temsys_real_t)0.0, NULL, &u);
            }
            samples[i] = (now_ns() - t0) / (double)BENCH_INNER;
        }
        report_bench("ctrl_pid", sizeof(st), CTRL_PID_BUFFER_SIZE(1), samples);
        ctrl_pid_deinit(h);
    }

    /* ctrl_imc (SO) */
    {
        ctrl_imc_storage_t st;
        temsys_real_t buf[CTRL_IMC_BUFFER_SIZE(1)];
        ctrl_imc_handle_t h = NULL;
        ctrl_imc_config_t cfg = CTRL_IMC_CONFIG_DEFAULT(1u, 0.01f, 1.0f, 0.5f, 0.2f, buf);
        cfg.order = CTRL_IMC_ORDER_SECOND;
        cfg.plant_time_constant2_s = (temsys_real_t)0.2;
        ctrl_imc_init(&st, &cfg, &h);
        temsys_real_t u = 0;
        for (size_t i = 0u; i < BENCH_OUTER; ++i) {
            const double t0 = now_ns();
            for (size_t j = 0u; j < BENCH_INNER; ++j) {
                (void)ctrl_imc_process_scalar(h, (temsys_real_t)1.0, (temsys_real_t)0.5, &u);
            }
            samples[i] = (now_ns() - t0) / (double)BENCH_INNER;
        }
        report_bench("ctrl_imc(SO)", sizeof(st), CTRL_IMC_BUFFER_SIZE(1), samples);
        ctrl_imc_deinit(h);
    }

    /* ctrl_dtc (SO) */
    {
        ctrl_dtc_storage_t st;
        temsys_real_t buf[CTRL_DTC_BUFFER_SIZE(8)];
        ctrl_dtc_handle_t h = NULL;
        ctrl_dtc_config_t cfg = {
            .model = CTRL_DTC_MODEL_SECOND_ORDER,
            .sample_period_s = (temsys_real_t)0.01,
            .plant_gain = (temsys_real_t)1.0,
            .plant_natural_freq_rad_s = (temsys_real_t)4.0,
            .plant_damping_ratio = (temsys_real_t)0.7,
            .delay_steps = 8u,
            .delay_buffer = buf
        };
        ctrl_dtc_init(&st, &cfg, &h);
        temsys_real_t yc = 0;
        for (size_t i = 0u; i < BENCH_OUTER; ++i) {
            const double t0 = now_ns();
            for (size_t j = 0u; j < BENCH_INNER; ++j) {
                (void)ctrl_dtc_compensate(h, (temsys_real_t)0.5, &yc);
                (void)ctrl_dtc_update_control(h, (temsys_real_t)1.0);
            }
            samples[i] = (now_ns() - t0) / (double)BENCH_INNER;
        }
        report_bench("ctrl_dtc(SO,d=8)", sizeof(st), CTRL_DTC_BUFFER_SIZE(8), samples);
        ctrl_dtc_deinit(h);
    }

    free(samples);
    return 0;
}
