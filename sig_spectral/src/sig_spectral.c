/**
 * @file sig_spectral.c
 * @brief Goertzel detector and radix-2 real FFT implementation.
 */

#include "sig_spectral.h"
#include <string.h>

static bool sig_spectral_is_power_of_two(size_t n)
{
    return (n >= 4u) && ((n & (n - 1u)) == 0u);
}

temsys_status_t sig_spectral_goertzel_init(sig_spectral_goertzel_t *g,
                                           temsys_real_t target_freq_hz,
                                           temsys_real_t sample_rate_hz,
                                           size_t block_size)
{
    if (g == NULL || block_size == 0u ||
        !TEMSYS_ISFINITE(target_freq_hz) || !TEMSYS_ISFINITE(sample_rate_hz) ||
        sample_rate_hz <= (temsys_real_t)0.0 || target_freq_hz < (temsys_real_t)0.0 ||
        target_freq_hz >= (sample_rate_hz * (temsys_real_t)0.5)) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    memset(g, 0, sizeof(*g));
    g->target_freq_hz = target_freq_hz;
    g->sample_rate_hz = sample_rate_hz;
    g->block_size = block_size;
    const temsys_real_t omega = TEMSYS_TWO_PI * (target_freq_hz / sample_rate_hz);
    g->coeff = (temsys_real_t)2.0 * TEMSYS_COS(omega);
    g->initialized = true;
    return TEMSYS_OK;
}

temsys_status_t sig_spectral_goertzel_reset(sig_spectral_goertzel_t *g)
{
    if (g == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!g->initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    g->s1 = (temsys_real_t)0.0;
    g->s2 = (temsys_real_t)0.0;
    g->last_power = (temsys_real_t)0.0;
    g->sample_count = 0u;
    g->has_result = false;
    return TEMSYS_OK;
}

temsys_status_t sig_spectral_goertzel_push(sig_spectral_goertzel_t *g,
                                           temsys_real_t sample,
                                           bool *out_block_ready)
{
    if (g == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!g->initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
#if TEMSYS_ENABLE_SAFETY_CHECKS
    if (!TEMSYS_ISFINITE(sample)) {
        if (out_block_ready != NULL) {
            *out_block_ready = false;
        }
        return TEMSYS_ERR_NON_FINITE;
    }
#endif

    const temsys_real_t s0 = sample + (g->coeff * g->s1) - g->s2;
    g->s2 = g->s1;
    g->s1 = s0;
    g->sample_count += 1u;

    bool ready = false;
    if (g->sample_count >= g->block_size) {
        temsys_real_t p = (g->s1 * g->s1) + (g->s2 * g->s2) - (g->coeff * g->s1 * g->s2);
        if (p < (temsys_real_t)0.0) {
            p = (temsys_real_t)0.0;
        }
        g->last_power = p;
        g->has_result = true;
        g->s1 = (temsys_real_t)0.0;
        g->s2 = (temsys_real_t)0.0;
        g->sample_count = 0u;
        ready = true;
    }

    if (out_block_ready != NULL) {
        *out_block_ready = ready;
    }
    return TEMSYS_OK;
}

temsys_status_t sig_spectral_goertzel_get_power(const sig_spectral_goertzel_t *g,
                                                temsys_real_t *out_power)
{
    if (g == NULL || out_power == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!g->initialized || !g->has_result) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    *out_power = g->last_power;
    return TEMSYS_OK;
}

temsys_status_t sig_spectral_goertzel_get_magnitude(const sig_spectral_goertzel_t *g,
                                                    temsys_real_t *out_magnitude)
{
    if (g == NULL || out_magnitude == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!g->initialized || !g->has_result) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    const temsys_real_t nyquist = (temsys_real_t)0.5 * g->sample_rate_hz;
    const bool is_dc_or_nyq = (g->target_freq_hz <= (temsys_real_t)0.0) ||
                              (TEMSYS_FABS(g->target_freq_hz - nyquist) <= ((temsys_real_t)1e-6 * g->sample_rate_hz));
    const temsys_real_t scale = is_dc_or_nyq ? (temsys_real_t)1.0 : (temsys_real_t)2.0;
    *out_magnitude = (scale * TEMSYS_SQRT(g->last_power)) / (temsys_real_t)g->block_size;
    return TEMSYS_OK;
}

temsys_status_t sig_spectral_rfft_init(sig_spectral_rfft_t *rfft,
                                       size_t n,
                                       bool apply_hann_window,
                                       temsys_real_t *work_buffer)
{
    if (rfft == NULL || work_buffer == NULL || !sig_spectral_is_power_of_two(n)) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    rfft->n = n;
    rfft->re = &work_buffer[0];
    rfft->im = &work_buffer[n];
    rfft->apply_hann_window = apply_hann_window;
    rfft->initialized = true;
    return TEMSYS_OK;
}

temsys_status_t sig_spectral_rfft_compute(sig_spectral_rfft_t *rfft,
                                          const temsys_real_t *time_samples,
                                          temsys_real_t *out_mag_bins)
{
    if (rfft == NULL || time_samples == NULL || out_mag_bins == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!rfft->initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    const size_t n = rfft->n;
    temsys_real_t *re = rfft->re;
    temsys_real_t *im = rfft->im;
    const temsys_real_t win_scale = rfft->apply_hann_window ? (temsys_real_t)2.0 : (temsys_real_t)1.0;

    for (size_t i = 0u; i < n; ++i) {
#if TEMSYS_ENABLE_SAFETY_CHECKS
        if (!TEMSYS_ISFINITE(time_samples[i])) {
            return TEMSYS_ERR_NON_FINITE;
        }
#endif
        temsys_real_t x = time_samples[i];
        if (rfft->apply_hann_window) {
            const temsys_real_t w = (temsys_real_t)0.5 *
                ((temsys_real_t)1.0 - TEMSYS_COS((TEMSYS_TWO_PI * (temsys_real_t)i) / (temsys_real_t)n));
            x *= w;
        }
        re[i] = x;
        im[i] = (temsys_real_t)0.0;
    }

    /* Bit-reversal permutation. */
    for (size_t i = 1u, j = 0u; i < n; ++i) {
        size_t bit = n >> 1u;
        for (; (j & bit) != 0u; bit >>= 1u) {
            j ^= bit;
        }
        j ^= bit;
        if (i < j) {
            const temsys_real_t tr = re[i];
            re[i] = re[j];
            re[j] = tr;
        }
    }

    /* Iterative Cooley-Tukey radix-2 butterfly stages. */
    for (size_t len = 2u; len <= n; len <<= 1u) {
        const size_t half = len >> 1u;
        const temsys_real_t ang = -TEMSYS_TWO_PI / (temsys_real_t)len;
        const temsys_real_t wlen_re = TEMSYS_COS(ang);
        const temsys_real_t wlen_im = TEMSYS_SIN(ang);

        for (size_t i = 0u; i < n; i += len) {
            temsys_real_t w_re = (temsys_real_t)1.0;
            temsys_real_t w_im = (temsys_real_t)0.0;
            for (size_t j = 0u; j < half; ++j) {
                const size_t u_idx = i + j;
                const size_t v_idx = u_idx + half;
                const temsys_real_t vr = (re[v_idx] * w_re) - (im[v_idx] * w_im);
                const temsys_real_t vi = (re[v_idx] * w_im) + (im[v_idx] * w_re);

                re[v_idx] = re[u_idx] - vr;
                im[v_idx] = im[u_idx] - vi;
                re[u_idx] += vr;
                im[u_idx] += vi;

                const temsys_real_t next_w_re = (w_re * wlen_re) - (w_im * wlen_im);
                w_im = (w_re * wlen_im) + (w_im * wlen_re);
                w_re = next_w_re;
            }
        }
    }

    const temsys_real_t inv_n = (temsys_real_t)1.0 / (temsys_real_t)n;
    const size_t half_n = n >> 1u;
    for (size_t k = 0u; k <= half_n; ++k) {
        const temsys_real_t mag = TEMSYS_SQRT((re[k] * re[k]) + (im[k] * im[k])) * inv_n * win_scale;
        out_mag_bins[k] = (k == 0u || k == half_n) ? mag : ((temsys_real_t)2.0 * mag);
    }

    return TEMSYS_OK;
}

temsys_status_t sig_spectral_rfft_peak_freq(const temsys_real_t *mag_bins,
                                            size_t n,
                                            temsys_real_t sample_rate_hz,
                                            size_t *out_bin,
                                            temsys_real_t *out_freq_hz,
                                            temsys_real_t *out_mag)
{
    if (mag_bins == NULL || !sig_spectral_is_power_of_two(n) ||
        !TEMSYS_ISFINITE(sample_rate_hz) || sample_rate_hz <= (temsys_real_t)0.0) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    const size_t half_n = n >> 1u;
    if (!TEMSYS_ISFINITE(mag_bins[1u])) {
        return TEMSYS_ERR_NON_FINITE;
    }
    size_t best_k = 1u;
    temsys_real_t best_mag = mag_bins[1u];
    for (size_t k = 2u; k <= half_n; ++k) {
        if (!TEMSYS_ISFINITE(mag_bins[k])) {
            return TEMSYS_ERR_NON_FINITE;
        }
        if (mag_bins[k] > best_mag) {
            best_mag = mag_bins[k];
            best_k = k;
        }
    }

    if (out_bin != NULL) {
        *out_bin = best_k;
    }
    if (out_freq_hz != NULL) {
        *out_freq_hz = ((temsys_real_t)best_k * sample_rate_hz) / (temsys_real_t)n;
    }
    if (out_mag != NULL) {
        *out_mag = best_mag;
    }
    return TEMSYS_OK;
}
