#ifndef AUDIT_COMMON_H
#define AUDIT_COMMON_H

#include "temsys_types.h"
#include <float.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define AUDIT_PI_L 3.14159265358979323846264338327950288L

#if TEMSYS_USE_DOUBLE
#define AUDIT_TIER_A_REL       1e-12L
#define AUDIT_TIER_A_ABS_ZERO  1e-13L
#define AUDIT_TIER_A_PARSEVAL  1e-11L
#define AUDIT_TIER_B_REL       1e-10L
#define AUDIT_TIER_B_ASYM      1e-13L
#define AUDIT_TIER_C_NORM      1e-12L
#define AUDIT_TIER_C_DEG       1e-6L
#define AUDIT_SUBNORMAL_VAL    ((temsys_real_t)(DBL_MIN * 0.25))
#define AUDIT_PRECISION_NAME   "float64"
#else
#define AUDIT_TIER_A_REL       1e-5L
#define AUDIT_TIER_A_ABS_ZERO  1e-6L
#define AUDIT_TIER_A_PARSEVAL  1e-4L
#define AUDIT_TIER_B_REL       1e-4L
#define AUDIT_TIER_B_ASYM      1e-6L
#define AUDIT_TIER_C_NORM      1e-6L
#define AUDIT_TIER_C_DEG       1e-2L
#define AUDIT_SUBNORMAL_VAL    ((temsys_real_t)(FLT_MIN * 0.25f))
#define AUDIT_PRECISION_NAME   "float32"
#endif

#if defined(AUDIT_HEAP_TRAP_ENABLED) && AUDIT_HEAP_TRAP_ENABLED
void audit_heap_trap_arm(void);
void audit_heap_trap_disarm(void);
uint64_t audit_heap_trap_count(void);
#else
static inline void audit_heap_trap_arm(void) {}
static inline void audit_heap_trap_disarm(void) {}
static inline uint64_t audit_heap_trap_count(void) { return 0ULL; }
#endif

typedef struct {
    const char *suite_name;
    uint64_t checks_total;
    uint64_t checks_passed;
    uint64_t checks_failed;
    uint64_t cases_run;
    uint64_t failure_prints;
    uint64_t max_failure_prints;
    long double worst_rel_err;
    long double worst_abs_err;
} audit_ctx_t;

static inline void audit_ctx_init(audit_ctx_t *ctx, const char *name)
{
    memset(ctx, 0, sizeof(*ctx));
    ctx->suite_name = name;
    ctx->max_failure_prints = 64ULL;
}

static inline void audit_record(audit_ctx_t *ctx, bool cond, const char *tag, const char *detail)
{
    ctx->checks_total++;
    if (cond) {
        ctx->checks_passed++;
    } else {
        ctx->checks_failed++;
        if (ctx->failure_prints < ctx->max_failure_prints) {
            ctx->failure_prints++;
            fprintf(stdout, "  [FAIL] %s | %s: %s\n", ctx->suite_name, tag, detail ? detail : "");
        }
    }
}

static inline void audit_check_near(audit_ctx_t *ctx,
                                    const char *tag,
                                    long double got,
                                    long double expected,
                                    long double rel_tol,
                                    long double abs_tol)
{
    ctx->checks_total++;
    if (!isfinite((double)got) || !isfinite((double)expected)) {
        ctx->checks_failed++;
        if (ctx->failure_prints < ctx->max_failure_prints) {
            ctx->failure_prints++;
            fprintf(stdout, "  [FAIL] %s | %s: non-finite got=%.9Le expected=%.9Le\n",
                    ctx->suite_name, tag, got, expected);
        }
        return;
    }
    const long double diff = fabsl(got - expected);
    const long double denom = fmaxl(fabsl(expected), 1.0e-30L);
    const long double rel = (fabsl(expected) >= 1.0e-3L) ? (diff / denom) : 0.0L;
    if (diff > ctx->worst_abs_err) {
        ctx->worst_abs_err = diff;
    }
    if (rel > ctx->worst_rel_err) {
        ctx->worst_rel_err = rel;
    }
    const long double limit = fmaxl(abs_tol, rel_tol * fabsl(expected));
    if (diff <= limit) {
        ctx->checks_passed++;
    } else {
        ctx->checks_failed++;
        if (ctx->failure_prints < ctx->max_failure_prints) {
            ctx->failure_prints++;
            fprintf(stdout,
                    "  [FAIL] %s | %s: got=%.12Lg exp=%.12Lg abs=%.3Le rel=%.3Le lim=%.3Le\n",
                    ctx->suite_name, tag, got, expected, diff, diff / denom, limit);
        }
    }
}

static inline void audit_ctx_summary(const audit_ctx_t *ctx)
{
    fprintf(stdout,
            "[SUMMARY] %-28s | precision=%s | cases=%llu | checks=%llu | pass=%llu | fail=%llu | worst_abs=%.3Le | worst_rel=%.3Le\n",
            ctx->suite_name,
            AUDIT_PRECISION_NAME,
            (unsigned long long)ctx->cases_run,
            (unsigned long long)ctx->checks_total,
            (unsigned long long)ctx->checks_passed,
            (unsigned long long)ctx->checks_failed,
            ctx->worst_abs_err,
            ctx->worst_rel_err);
}

/* SplitMix64 deterministic PRNG for reproducible sweeps and fuzzing. */
typedef struct {
    uint64_t state;
} audit_rng_t;

static inline uint64_t audit_rng_u64(audit_rng_t *rng)
{
    uint64_t z = (rng->state += 0x9E3779B97F4A7C15ULL);
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
    return z ^ (z >> 31);
}

static inline double audit_rng_uniform(audit_rng_t *rng, double lo, double hi)
{
    const double u = (double)(audit_rng_u64(rng) >> 11) * (1.0 / 9007199254740992.0);
    return lo + (hi - lo) * u;
}

static inline double audit_rng_normal(audit_rng_t *rng)
{
    double u1 = audit_rng_uniform(rng, 1e-12, 1.0);
    double u2 = audit_rng_uniform(rng, 0.0, 1.0);
    return sqrt(-2.0 * log(u1)) * cos(2.0 * 3.14159265358979323846 * u2);
}

static inline temsys_real_t audit_make_qnan(void)
{
    return (temsys_real_t)NAN;
}

static inline temsys_real_t audit_make_inf(bool negative)
{
    return negative ? (temsys_real_t)(-INFINITY) : (temsys_real_t)INFINITY;
}

static inline temsys_real_t audit_make_neg_zero(void)
{
    return (temsys_real_t)(-0.0);
}

#endif
