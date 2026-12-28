/**
 * @file sig_spectral.h
 * @brief Lightweight embedded spectral analysis: Goertzel detector and
 *        caller-buffer static radix-2 real FFT.
 */

#pragma once

#include "temsys_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ---- Goertzel single-frequency detector ---- */

typedef struct {
    temsys_real_t target_freq_hz;
    temsys_real_t sample_rate_hz;
    temsys_real_t coeff;
    temsys_real_t s1;
    temsys_real_t s2;
    temsys_real_t last_power;
    size_t block_size;
    size_t sample_count;
    bool initialized;
    bool has_result;
} sig_spectral_goertzel_t;

temsys_status_t sig_spectral_goertzel_init(sig_spectral_goertzel_t *g,
                                           temsys_real_t target_freq_hz,
                                           temsys_real_t sample_rate_hz,
                                           size_t block_size);

temsys_status_t sig_spectral_goertzel_reset(sig_spectral_goertzel_t *g);

temsys_status_t sig_spectral_goertzel_push(sig_spectral_goertzel_t *g,
                                           temsys_real_t sample,
                                           bool *out_block_ready);

temsys_status_t sig_spectral_goertzel_get_power(const sig_spectral_goertzel_t *g,
                                                temsys_real_t *out_power);

temsys_status_t sig_spectral_goertzel_get_magnitude(const sig_spectral_goertzel_t *g,
                                                    temsys_real_t *out_magnitude);

/* ---- Caller-buffer static radix-2 real FFT ---- */

/* Number of temsys_real_t elements required in work_buffer for FFT length n. */
#define SIG_SPECTRAL_RFFT_BUFFER_SIZE(n) ((n) * 2u)

typedef struct {
    size_t n;
    temsys_real_t *re;
    temsys_real_t *im;
    bool apply_hann_window;
    bool initialized;
} sig_spectral_rfft_t;

temsys_status_t sig_spectral_rfft_init(sig_spectral_rfft_t *rfft,
                                       size_t n,
                                       bool apply_hann_window,
                                       temsys_real_t *work_buffer);

/**
 * @brief Compute single-sided magnitude spectrum (n/2 + 1 bins).
 */
temsys_status_t sig_spectral_rfft_compute(sig_spectral_rfft_t *rfft,
                                          const temsys_real_t *time_samples,
                                          temsys_real_t *out_mag_bins);

/**
 * @brief Find dominant spectral peak (skipping DC bin 0).
 */
temsys_status_t sig_spectral_rfft_peak_freq(const temsys_real_t *mag_bins,
                                            size_t n,
                                            temsys_real_t sample_rate_hz,
                                            size_t *out_bin,
                                            temsys_real_t *out_freq_hz,
                                            temsys_real_t *out_mag);

#ifdef __cplusplus
}
#endif
