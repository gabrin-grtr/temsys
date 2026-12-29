/**
 * @file sig_utils.h
 * @brief Signal conditioning, sensor voting, Welford statistics, CUSUM event
 *        detection, and I/Q phase and frequency helpers.
 */

#pragma once

#include "temsys_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Inline conditioning helpers */

static inline temsys_real_t sig_utils_clamp(temsys_real_t x, temsys_real_t lo, temsys_real_t hi)
{
    return TEMSYS_CLAMP(x, lo, hi);
}

static inline temsys_real_t sig_utils_deadzone(temsys_real_t x, temsys_real_t half_width)
{
    if (!TEMSYS_ISFINITE(x)) {
        return x;
    }
    if (half_width <= (temsys_real_t)0.0) {
        return x;
    }
    if (x > half_width) {
        return x - half_width;
    }
    if (x < -half_width) {
        return x + half_width;
    }
    return (temsys_real_t)0.0;
}

static inline temsys_real_t sig_utils_wrap_pi(temsys_real_t angle_rad)
{
    if (!TEMSYS_ISFINITE(angle_rad)) {
        return angle_rad;
    }
    temsys_real_t r = TEMSYS_FMOD(angle_rad + TEMSYS_PI, TEMSYS_TWO_PI);
    if (r < (temsys_real_t)0.0) {
        r += TEMSYS_TWO_PI;
    }
    r -= TEMSYS_PI;
    if (r >= TEMSYS_PI) {
        r = -TEMSYS_PI;
    }
    return r;
}

static inline bool sig_utils_hysteresis_step(temsys_real_t x,
                                             temsys_real_t low_thresh,
                                             temsys_real_t high_thresh,
                                             bool prev_state)
{
    if (x >= high_thresh) {
        return true;
    }
    if (x <= low_thresh) {
        return false;
    }
    return prev_state;
}

static inline void sig_utils_quadrature_mix(temsys_real_t sample,
                                            temsys_real_t osc_phase_rad,
                                            temsys_real_t *out_i,
                                            temsys_real_t *out_q)
{
    if (out_i != NULL) {
        *out_i = sample * TEMSYS_COS(osc_phase_rad);
    }
    if (out_q != NULL) {
        *out_q = -sample * TEMSYS_SIN(osc_phase_rad);
    }
}

static inline temsys_real_t sig_utils_envelope(temsys_real_t i_val, temsys_real_t q_val)
{
    const temsys_real_t ai = TEMSYS_FABS(i_val);
    const temsys_real_t aq = TEMSYS_FABS(q_val);
    if (!TEMSYS_ISFINITE(ai) || !TEMSYS_ISFINITE(aq)) {
        return ai + aq;
    }
    const temsys_real_t hi = (ai >= aq) ? ai : aq;
    const temsys_real_t lo = (ai >= aq) ? aq : ai;
    if (hi <= (temsys_real_t)0.0) {
        return (temsys_real_t)0.0;
    }
    const temsys_real_t ratio = lo / hi;
    return hi * TEMSYS_SQRT((temsys_real_t)1.0 + (ratio * ratio));
}

/* Phase unwrapper */

typedef struct {
    int64_t turns;
    temsys_real_t prev_wrapped;
    temsys_real_t unwrapped;
    bool initialized;
} sig_utils_unwrap_t;

temsys_status_t sig_utils_unwrap_init(sig_utils_unwrap_t *u);
temsys_status_t sig_utils_unwrap_reset(sig_utils_unwrap_t *u);
temsys_status_t sig_utils_unwrap_step(sig_utils_unwrap_t *u,
                                      temsys_real_t wrapped_rad,
                                      temsys_real_t *out_unwrapped_rad);

/**
 * @brief Estimate instantaneous frequency [Hz] from I/Q samples using unwrapped phase.
 */
temsys_status_t sig_utils_inst_freq_step(sig_utils_unwrap_t *u,
                                         temsys_real_t i_val,
                                         temsys_real_t q_val,
                                         temsys_real_t dt_s,
                                         temsys_real_t *out_freq_hz);

/* Incremental statistics using Welford recurrence */

typedef struct {
    uint64_t count;
    temsys_real_t mean;
    temsys_real_t m2;
    temsys_real_t scale;
    temsys_real_t scaled_sum_sq;
    temsys_real_t min_val;
    temsys_real_t max_val;
} sig_utils_stats_t;

typedef struct {
    uint64_t count;
    temsys_real_t mean;
    temsys_real_t variance;
    temsys_real_t rms;
    temsys_real_t min_val;
    temsys_real_t max_val;
} sig_utils_stats_summary_t;

temsys_status_t sig_utils_stats_init(sig_utils_stats_t *s);
temsys_status_t sig_utils_stats_reset(sig_utils_stats_t *s);
temsys_status_t sig_utils_stats_update(sig_utils_stats_t *s, temsys_real_t sample);
temsys_status_t sig_utils_stats_get(const sig_utils_stats_t *s, sig_utils_stats_summary_t *out);

/* Redundant sensor voter for 1 to 8 channels */

typedef enum {
    SIG_UTILS_VOTER_MEDIAN = 0,
    SIG_UTILS_VOTER_WEIGHTED = 1
} sig_utils_voter_mode_t;

typedef struct {
    sig_utils_voter_mode_t mode; /**< Voting strategy */
    temsys_real_t max_spread;    /**< Maximum deviation from median before exclusion [sig]. Values <= 0 disable */
} sig_utils_voter_config_t;

temsys_status_t sig_utils_vote(const sig_utils_voter_config_t *config,
                               const temsys_real_t *values,
                               const temsys_real_t *variances,
                               size_t count,
                               temsys_real_t *out_value,
                               temsys_fault_flags_t *out_flags);

/* Bilateral CUSUM change detector */

typedef struct {
    temsys_real_t mean_ref;
    temsys_real_t drift;
    temsys_real_t threshold;
    temsys_real_t g_pos;
    temsys_real_t g_neg;
    bool initialized;
} sig_utils_cusum_t;

temsys_status_t sig_utils_cusum_init(sig_utils_cusum_t *c,
                                     temsys_real_t mean_ref,
                                     temsys_real_t drift,
                                     temsys_real_t threshold);
temsys_status_t sig_utils_cusum_reset(sig_utils_cusum_t *c);
temsys_status_t sig_utils_cusum_update(sig_utils_cusum_t *c,
                                       temsys_real_t sample,
                                       int *out_event);

#ifdef __cplusplus
}
#endif
