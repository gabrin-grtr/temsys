/**
 * @file sig_utils.c
 * @brief Signal conditioning, sensor voting, statistics, CUSUM, and I/Q helpers.
 */

#include "sig_utils.h"
#include <string.h>

#define SIG_UTILS_MAX_VOTE_CH 8u

temsys_status_t sig_utils_unwrap_init(sig_utils_unwrap_t *u)
{
    if (u == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    memset(u, 0, sizeof(*u));
    return TEMSYS_OK;
}

temsys_status_t sig_utils_unwrap_reset(sig_utils_unwrap_t *u)
{
    return sig_utils_unwrap_init(u);
}

temsys_status_t sig_utils_unwrap_step(sig_utils_unwrap_t *u,
                                      temsys_real_t wrapped_rad,
                                      temsys_real_t *out_unwrapped_rad)
{
    if (u == NULL || out_unwrapped_rad == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
#if TEMSYS_ENABLE_SAFETY_CHECKS
    if (!TEMSYS_ISFINITE(wrapped_rad)) {
        return TEMSYS_ERR_NON_FINITE;
    }
#endif

    if (!u->initialized) {
        u->turns = 0;
        u->prev_wrapped = wrapped_rad;
        u->unwrapped = wrapped_rad;
        u->initialized = true;
    } else {
        const temsys_real_t raw_diff = wrapped_rad - u->prev_wrapped;
        const temsys_real_t delta = sig_utils_wrap_pi(raw_diff);
        const int64_t turn_delta = (int64_t)TEMSYS_ROUND((delta - raw_diff) / TEMSYS_TWO_PI);
        u->turns += turn_delta;
        u->prev_wrapped = wrapped_rad;
        u->unwrapped = wrapped_rad + ((temsys_real_t)u->turns * TEMSYS_TWO_PI);
    }

    *out_unwrapped_rad = u->unwrapped;
    return TEMSYS_OK;
}

temsys_status_t sig_utils_inst_freq_step(sig_utils_unwrap_t *u,
                                         temsys_real_t i_val,
                                         temsys_real_t q_val,
                                         temsys_real_t dt_s,
                                         temsys_real_t *out_freq_hz)
{
    if (u == NULL || out_freq_hz == NULL || !TEMSYS_ISFINITE(dt_s) || dt_s <= (temsys_real_t)0.0) {
        return TEMSYS_ERR_INVALID_ARG;
    }
#if TEMSYS_ENABLE_SAFETY_CHECKS
    if (!TEMSYS_ISFINITE(i_val) || !TEMSYS_ISFINITE(q_val)) {
        return TEMSYS_ERR_NON_FINITE;
    }
#endif

    const temsys_real_t phase = TEMSYS_ATAN2(q_val, i_val);
    const bool had_prev = u->initialized;
    const temsys_real_t prev_phase = u->prev_wrapped;
    temsys_real_t curr_unwrapped = (temsys_real_t)0.0;

    const temsys_status_t st = sig_utils_unwrap_step(u, phase, &curr_unwrapped);
    if (st != TEMSYS_OK) {
        return st;
    }

    if (!had_prev) {
        *out_freq_hz = (temsys_real_t)0.0;
    } else {
        const temsys_real_t dphase = sig_utils_wrap_pi(phase - prev_phase);
        *out_freq_hz = dphase / (TEMSYS_TWO_PI * dt_s);
    }
    return TEMSYS_OK;
}

temsys_status_t sig_utils_stats_init(sig_utils_stats_t *s)
{
    if (s == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    memset(s, 0, sizeof(*s));
    return TEMSYS_OK;
}

temsys_status_t sig_utils_stats_reset(sig_utils_stats_t *s)
{
    return sig_utils_stats_init(s);
}

temsys_status_t sig_utils_stats_update(sig_utils_stats_t *s, temsys_real_t sample)
{
    if (s == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
#if TEMSYS_ENABLE_SAFETY_CHECKS
    if (!TEMSYS_ISFINITE(sample)) {
        return TEMSYS_ERR_NON_FINITE;
    }
#endif

    s->count += 1u;
    const temsys_real_t abs_x = TEMSYS_FABS(sample);
    if (s->count == 1u) {
        s->mean = sample;
        s->m2 = (temsys_real_t)0.0;
        s->scale = abs_x;
        s->scaled_sum_sq = (abs_x > (temsys_real_t)0.0) ? (temsys_real_t)1.0 : (temsys_real_t)0.0;
        s->min_val = sample;
        s->max_val = sample;
    } else {
        const temsys_real_t delta = sample - s->mean;
        s->mean += delta / (temsys_real_t)s->count;
        const temsys_real_t delta2 = sample - s->mean;
        s->m2 += delta * delta2;
        if (abs_x > (temsys_real_t)0.0) {
            if (abs_x > s->scale) {
                const temsys_real_t r = s->scale / abs_x;
                s->scaled_sum_sq = (temsys_real_t)1.0 + (s->scaled_sum_sq * r * r);
                s->scale = abs_x;
            } else {
                const temsys_real_t r = abs_x / s->scale;
                s->scaled_sum_sq += r * r;
            }
        }
        if (sample < s->min_val) {
            s->min_val = sample;
        }
        if (sample > s->max_val) {
            s->max_val = sample;
        }
    }
    return TEMSYS_OK;
}

temsys_status_t sig_utils_stats_get(const sig_utils_stats_t *s, sig_utils_stats_summary_t *out)
{
    if (s == NULL || out == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    out->count = s->count;
    if (s->count == 0u) {
        out->mean = (temsys_real_t)0.0;
        out->variance = (temsys_real_t)0.0;
        out->rms = (temsys_real_t)0.0;
        out->min_val = (temsys_real_t)0.0;
        out->max_val = (temsys_real_t)0.0;
        return TEMSYS_OK;
    }

    out->mean = s->mean;
    out->variance = (s->count > 1u) ? (s->m2 / (temsys_real_t)(s->count - 1u)) : (temsys_real_t)0.0;
    if (out->variance < (temsys_real_t)0.0) {
        out->variance = (temsys_real_t)0.0;
    }
    out->rms = s->scale * TEMSYS_SQRT(s->scaled_sum_sq / (temsys_real_t)s->count);
    out->min_val = s->min_val;
    out->max_val = s->max_val;
    return TEMSYS_OK;
}

static void sig_utils_sort_small(temsys_real_t *arr, size_t n)
{
    for (size_t i = 1u; i < n; ++i) {
        const temsys_real_t key = arr[i];
        size_t j = i;
        while (j > 0u && arr[j - 1u] > key) {
            arr[j] = arr[j - 1u];
            --j;
        }
        arr[j] = key;
    }
}

temsys_status_t sig_utils_vote(const sig_utils_voter_config_t *config,
                               const temsys_real_t *values,
                               const temsys_real_t *variances,
                               size_t count,
                               temsys_real_t *out_value,
                               temsys_fault_flags_t *out_flags)
{
    if (config == NULL || values == NULL || out_value == NULL ||
        count == 0u || count > SIG_UTILS_MAX_VOTE_CH) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!TEMSYS_ISFINITE(config->max_spread)) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    temsys_fault_flags_t flags = TEMSYS_FAULT_NONE;
    temsys_real_t valid_vals[SIG_UTILS_MAX_VOTE_CH];
    temsys_real_t valid_vars[SIG_UTILS_MAX_VOTE_CH];
    size_t valid_n = 0u;

    for (size_t i = 0u; i < count; ++i) {
        if (!TEMSYS_ISFINITE(values[i])) {
            flags |= TEMSYS_FAULT_NON_FINITE_INPUT;
            continue;
        }
        temsys_real_t var = (temsys_real_t)1.0;
        if (variances != NULL) {
            if (!TEMSYS_ISFINITE(variances[i]) || variances[i] <= (temsys_real_t)0.0) {
                flags |= TEMSYS_FAULT_NON_FINITE_INPUT;
                continue;
            }
            var = variances[i];
        }
        valid_vals[valid_n] = values[i];
        valid_vars[valid_n] = var;
        ++valid_n;
    }

    if (out_flags != NULL) {
        *out_flags = flags;
    }
    if (valid_n == 0u) {
        return TEMSYS_ERR_NON_FINITE;
    }

    temsys_real_t sorted[SIG_UTILS_MAX_VOTE_CH];
    memcpy(sorted, valid_vals, sizeof(temsys_real_t) * valid_n);
    sig_utils_sort_small(sorted, valid_n);

    const temsys_real_t med = ((valid_n % 2u) == 1u)
        ? sorted[valid_n / 2u]
        : ((sorted[(valid_n / 2u) - 1u] + sorted[valid_n / 2u]) * (temsys_real_t)0.5);

    if (config->mode == SIG_UTILS_VOTER_MEDIAN) {
        if (config->max_spread > (temsys_real_t)0.0) {
            for (size_t i = 0u; i < valid_n; ++i) {
                if (TEMSYS_FABS(valid_vals[i] - med) > config->max_spread) {
                    flags |= TEMSYS_FAULT_OUT_OF_RANGE;
                }
            }
        }
        if (out_flags != NULL) {
            *out_flags = flags;
        }
        *out_value = med;
        return TEMSYS_OK;
    }

    /* Inverse-variance weighted fusion with optional median-spread outlier exclusion. */
    temsys_real_t w_sum = (temsys_real_t)0.0;
    temsys_real_t x_sum = (temsys_real_t)0.0;
    for (size_t i = 0u; i < valid_n; ++i) {
        if (config->max_spread > (temsys_real_t)0.0 &&
            TEMSYS_FABS(valid_vals[i] - med) > config->max_spread) {
            flags |= TEMSYS_FAULT_OUT_OF_RANGE;
            continue;
        }
        const temsys_real_t w = (temsys_real_t)1.0 / valid_vars[i];
        w_sum += w;
        x_sum += w * valid_vals[i];
    }

    if (out_flags != NULL) {
        *out_flags = flags;
    }
    if (w_sum <= (temsys_real_t)0.0) {
        *out_value = med;
    } else {
        *out_value = x_sum / w_sum;
    }
    return TEMSYS_OK;
}

temsys_status_t sig_utils_cusum_init(sig_utils_cusum_t *c,
                                     temsys_real_t mean_ref,
                                     temsys_real_t drift,
                                     temsys_real_t threshold)
{
    if (c == NULL || !TEMSYS_ISFINITE(mean_ref) || !TEMSYS_ISFINITE(drift) ||
        !TEMSYS_ISFINITE(threshold) || drift < (temsys_real_t)0.0 ||
        threshold <= (temsys_real_t)0.0) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    c->mean_ref = mean_ref;
    c->drift = drift;
    c->threshold = threshold;
    c->g_pos = (temsys_real_t)0.0;
    c->g_neg = (temsys_real_t)0.0;
    c->initialized = true;
    return TEMSYS_OK;
}

temsys_status_t sig_utils_cusum_reset(sig_utils_cusum_t *c)
{
    if (c == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!c->initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    c->g_pos = (temsys_real_t)0.0;
    c->g_neg = (temsys_real_t)0.0;
    return TEMSYS_OK;
}

temsys_status_t sig_utils_cusum_update(sig_utils_cusum_t *c,
                                       temsys_real_t sample,
                                       int *out_event)
{
    if (c == NULL || out_event == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!c->initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
#if TEMSYS_ENABLE_SAFETY_CHECKS
    if (!TEMSYS_ISFINITE(sample)) {
        *out_event = 0;
        return TEMSYS_ERR_NON_FINITE;
    }
#endif

    const temsys_real_t diff = sample - c->mean_ref;
    c->g_pos = TEMSYS_FMAX((temsys_real_t)0.0, c->g_pos + diff - c->drift);
    c->g_neg = TEMSYS_FMAX((temsys_real_t)0.0, c->g_neg - diff - c->drift);

    if (c->g_pos > c->threshold) {
        *out_event = 1;
        c->g_pos = (temsys_real_t)0.0;
    } else if (c->g_neg > c->threshold) {
        *out_event = -1;
        c->g_neg = (temsys_real_t)0.0;
    } else {
        *out_event = 0;
    }
    return TEMSYS_OK;
}
