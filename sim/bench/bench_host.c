/**
 * @file bench_host.c
 * @brief Host latency and static-footprint benchmark suite for Temsys modules.
 */

#define _POSIX_C_SOURCE 200809L

#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "att_madgwick.h"
#include "att_mahony.h"
#include "ctrl_autotune.h"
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

#define BENCH_OUTER    1000u
#define BENCH_INNER    100u
#define BENCH_MAX_ROWS 32u
#define BENCH_COL_GAP  4u

typedef struct {
    const char *name;
    size_t storage_bytes;
    size_t buf_elems;
    double p50_ns;
    double p95_ns;
    double p99_ns;
} bench_row_t;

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

static void record_bench(bench_row_t *rows,
                         size_t *row_count,
                         const char *name,
                         size_t storage_bytes,
                         size_t buf_elems,
                         double *samples)
{
    if (*row_count >= BENCH_MAX_ROWS) {
        return;
    }
    qsort(samples, BENCH_OUTER, sizeof(double), cmp_double);
    bench_row_t *r = &rows[*row_count];
    r->name = name;
    r->storage_bytes = storage_bytes;
    r->buf_elems = buf_elems;
    r->p50_ns = samples[BENCH_OUTER / 2u];
    r->p95_ns = samples[(BENCH_OUTER * 95u) / 100u];
    r->p99_ns = samples[(BENCH_OUTER * 99u) / 100u];
    (*row_count)++;
}

static size_t max_size(size_t a, size_t b)
{
    return (a > b) ? a : b;
}

static void print_rule(size_t width)
{
    for (size_t i = 0u; i < width; ++i) {
        fputs("\xe2\x94\x80", stdout);
    }
    putchar('\n');
}

static void print_table(const bench_row_t *rows, size_t row_count)
{
    static const char *headers[6] = {
        "Module", "Storage (B)", "Buffer (elems)", "p50 (ns)", "p95 (ns)", "p99 (ns)"
    };
    /* Minimum widths provide breathing room if numbers grow by several orders of magnitude. */
    size_t w[6] = { 20u, 13u, 16u, 11u, 11u, 11u };
    char cells[BENCH_MAX_ROWS][5][32];

    for (size_t c = 0u; c < 6u; ++c) {
        w[c] = max_size(w[c], strlen(headers[c]));
    }

    for (size_t i = 0u; i < row_count; ++i) {
        w[0] = max_size(w[0], strlen(rows[i].name) + 2u);
        (void)snprintf(cells[i][0], sizeof(cells[i][0]), "%zu", rows[i].storage_bytes);
        (void)snprintf(cells[i][1], sizeof(cells[i][1]), "%zu", rows[i].buf_elems);
        (void)snprintf(cells[i][2], sizeof(cells[i][2]), "%.1f", rows[i].p50_ns);
        (void)snprintf(cells[i][3], sizeof(cells[i][3]), "%.1f", rows[i].p95_ns);
        (void)snprintf(cells[i][4], sizeof(cells[i][4]), "%.1f", rows[i].p99_ns);

        for (size_t c = 0u; c < 5u; ++c) {
            w[c + 1u] = max_size(w[c + 1u], strlen(cells[i][c]) + 2u);
        }
    }

    const size_t total_width = w[0] + w[1] + w[2] + w[3] + w[4] + w[5] + (5u * BENCH_COL_GAP);

    printf("Temsys Benchmark\n");
    printf("Samples: %u \xc3\x97 %u \xe2\x94\x82 Real: %zu B \xe2\x94\x82 Safety checks: %s \xe2\x94\x82 Diagnostics: %s\n\n",
           BENCH_OUTER, BENCH_INNER, sizeof(temsys_real_t),
           TEMSYS_ENABLE_SAFETY_CHECKS ? "on" : "off",
           TEMSYS_ENABLE_DIAGNOSTICS ? "on" : "off");

    printf("%-*s%*s%*s%*s%*s%*s\n",
           (int)w[0], headers[0],
           (int)(w[1] + BENCH_COL_GAP), headers[1],
           (int)(w[2] + BENCH_COL_GAP), headers[2],
           (int)(w[3] + BENCH_COL_GAP), headers[3],
           (int)(w[4] + BENCH_COL_GAP), headers[4],
           (int)(w[5] + BENCH_COL_GAP), headers[5]);
    print_rule(total_width);

    for (size_t i = 0u; i < row_count; ++i) {
        printf("%-*s%*s%*s%*s%*s%*s\n",
               (int)w[0], rows[i].name,
               (int)(w[1] + BENCH_COL_GAP), cells[i][0],
               (int)(w[2] + BENCH_COL_GAP), cells[i][1],
               (int)(w[3] + BENCH_COL_GAP), cells[i][2],
               (int)(w[4] + BENCH_COL_GAP), cells[i][3],
               (int)(w[5] + BENCH_COL_GAP), cells[i][4]);
    }
}

static void print_json(const bench_row_t *rows, size_t row_count)
{
    printf("{\n  \"outer\": %u,\n  \"inner\": %u,\n  \"real_bytes\": %zu,\n"
           "  \"safety_checks\": %d,\n  \"diagnostics\": %d,\n  \"benchmarks\": [\n",
           BENCH_OUTER, BENCH_INNER, sizeof(temsys_real_t),
           TEMSYS_ENABLE_SAFETY_CHECKS, TEMSYS_ENABLE_DIAGNOSTICS);
    for (size_t i = 0u; i < row_count; ++i) {
        printf("    {\"name\": \"%s\", \"storage_bytes\": %zu, \"buf_elems\": %zu, "
               "\"p50_ns\": %.1f, \"p95_ns\": %.1f, \"p99_ns\": %.1f}%s\n",
               rows[i].name, rows[i].storage_bytes, rows[i].buf_elems,
               rows[i].p50_ns, rows[i].p95_ns, rows[i].p99_ns,
               ((i + 1u) < row_count) ? "," : "");
    }
    printf("  ]\n}\n");
}

static temsys_status_t bench_ekf_predict(const temsys_real_t *x,
                                         const temsys_real_t *u,
                                         temsys_real_t dt_s,
                                         temsys_real_t *out_x_next,
                                         temsys_real_t *out_f,
                                         void *ctx)
{
    (void)u;
    (void)ctx;
    const temsys_real_t half_dt2 = (temsys_real_t)0.5 * dt_s * dt_s;
    out_x_next[0] = x[0] + (x[1] * dt_s) + (x[2] * half_dt2);
    out_x_next[1] = x[1] + (x[2] * dt_s);
    out_x_next[2] = x[2];

    out_f[0] = (temsys_real_t)1.0; out_f[1] = dt_s;                out_f[2] = half_dt2;
    out_f[3] = (temsys_real_t)0.0; out_f[4] = (temsys_real_t)1.0;  out_f[5] = dt_s;
    out_f[6] = (temsys_real_t)0.0; out_f[7] = (temsys_real_t)0.0;  out_f[8] = (temsys_real_t)1.0;
    return TEMSYS_OK;
}

static temsys_status_t bench_ekf_meas(const temsys_real_t *x,
                                      temsys_real_t *out_h,
                                      temsys_real_t *out_h_row,
                                      void *ctx)
{
    (void)ctx;
    const temsys_real_t d = (temsys_real_t)5.0;
    const temsys_real_t r = TEMSYS_SQRT((x[0] * x[0]) + (d * d));
    *out_h = r;
    out_h_row[0] = x[0] / r;
    out_h_row[1] = (temsys_real_t)0.0;
    out_h_row[2] = (temsys_real_t)0.0;
    return TEMSYS_OK;
}

int main(int argc, char **argv)
{
    bool json_mode = false;
    for (int a = 1; a < argc; ++a) {
        if (strcmp(argv[a], "--json") == 0) {
            json_mode = true;
        }
    }

    double *samples = (double *)calloc(BENCH_OUTER, sizeof(double));
    if (samples == NULL) {
        fprintf(stderr, "Allocation failed\n");
        return 1;
    }

    bench_row_t rows[BENCH_MAX_ROWS];
    size_t row_count = 0u;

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
        record_bench(rows, &row_count, "flt_lpf", sizeof(st), FLT_LPF_BUFFER_SIZE(1), samples);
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
        record_bench(rows, &row_count, "flt_abg", sizeof(st), FLT_ABG_BUFFER_SIZE(1), samples);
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
        record_bench(rows, &row_count, "flt_median(w=5)", sizeof(st), FLT_MEDIAN_BUFFER_SIZE(1, 5), samples);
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
        record_bench(rows, &row_count, "flt_biquad(s=2)", sizeof(st), FLT_BIQUAD_BUFFER_SIZE(1, 2), samples);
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
        record_bench(rows, &row_count, "flt_notch", sizeof(st), FLT_NOTCH_BUFFER_SIZE(1), samples);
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
        record_bench(rows, &row_count, "obs_kalman(CA)", sizeof(st), 0u, samples);
        obs_kalman_deinit(h);
    }

    /* obs_ekf (3D nonlinear) */
    {
        obs_ekf_storage_t st;
        obs_ekf_handle_t h = NULL;
        obs_ekf_config_t cfg = {
            .dim = 3u,
            .predict_fn = bench_ekf_predict,
            .process_noise_std_scalar = (temsys_real_t)0.1,
            .initial_std_scalar = (temsys_real_t)1.0,
            .gate_sigma = (temsys_real_t)5.0
        };
        obs_ekf_init(&st, &cfg, &h);
        for (size_t i = 0u; i < BENCH_OUTER; ++i) {
            const double t0 = now_ns();
            for (size_t j = 0u; j < BENCH_INNER; ++j) {
                (void)obs_ekf_predict(h, NULL, (temsys_real_t)0.01);
                (void)obs_ekf_update_scalar(h, (temsys_real_t)5.2, (temsys_real_t)0.1, bench_ekf_meas, NULL);
            }
            samples[i] = (now_ns() - t0) / (double)BENCH_INNER;
        }
        record_bench(rows, &row_count, "obs_ekf(3D)", sizeof(st), 0u, samples);
        obs_ekf_deinit(h);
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
        record_bench(rows, &row_count, "att_madgwick(6)", sizeof(st), 0u, samples);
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
        record_bench(rows, &row_count, "att_mahony(6)", sizeof(st), 0u, samples);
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
        record_bench(rows, &row_count, "ctrl_pid", sizeof(st), CTRL_PID_BUFFER_SIZE(1), samples);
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
        record_bench(rows, &row_count, "ctrl_imc(SO)", sizeof(st), CTRL_IMC_BUFFER_SIZE(1), samples);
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
        record_bench(rows, &row_count, "ctrl_dtc(SO,d=8)", sizeof(st), CTRL_DTC_BUFFER_SIZE(8), samples);
        ctrl_dtc_deinit(h);
    }

    /* ctrl_autotune (relay step) */
    {
        ctrl_autotune_storage_t st;
        ctrl_autotune_handle_t h = NULL;
        ctrl_autotune_config_t cfg = {
            .method = CTRL_AUTOTUNE_METHOD_RELAY,
            .rule = CTRL_AUTOTUNE_RULE_IMC_LAMBDA,
            .sample_period_s = (temsys_real_t)0.01,
            .setpoint = (temsys_real_t)5.0,
            .bias_output = (temsys_real_t)1.0,
            .output_step = (temsys_real_t)0.5,
            .hysteresis = (temsys_real_t)0.1,
            .min_cycles = 100000u,
            .timeout_s = (temsys_real_t)100000.0
        };
        ctrl_autotune_init(&st, &cfg, &h);
        ctrl_autotune_start(h);
        temsys_real_t u = (temsys_real_t)0.0;
        ctrl_autotune_state_t state = CTRL_AUTOTUNE_STATE_IDLE;
        for (size_t i = 0u; i < BENCH_OUTER; ++i) {
            const double t0 = now_ns();
            for (size_t j = 0u; j < BENCH_INNER; ++j) {
                const temsys_real_t y = (temsys_real_t)5.0 + (((j & 1u) != 0u) ? (temsys_real_t)0.2 : (temsys_real_t)-0.2);
                (void)ctrl_autotune_step(h, y, &u, &state);
            }
            samples[i] = (now_ns() - t0) / (double)BENCH_INNER;
        }
        record_bench(rows, &row_count, "ctrl_autotune", sizeof(st), 0u, samples);
        ctrl_autotune_deinit(h);
    }

    if (json_mode) {
        print_json(rows, row_count);
    } else {
        print_table(rows, row_count);
    }

    free(samples);
    return 0;
}
