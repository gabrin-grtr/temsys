/**
 * @file test_sig_spectral.c
 * @brief Unit tests for sig_spectral (Goertzel and static RFFT).
 */

#include <stdio.h>
#include <assert.h>
#include <math.h>
#include "sig_spectral.h"

static void test_goertzel_tone(void)
{
    sig_spectral_goertzel_t g_hit;
    sig_spectral_goertzel_t g_miss;
    const temsys_real_t fs = 1000.0f;
    const size_t n = 100u;

    assert(sig_spectral_goertzel_init(&g_hit, 50.0f, fs, n) == TEMSYS_OK);
    assert(sig_spectral_goertzel_init(&g_miss, 120.0f, fs, n) == TEMSYS_OK);

    bool ready_hit = false;
    bool ready_miss = false;
    for (size_t k = 0u; k < n; ++k) {
        const temsys_real_t x = (temsys_real_t)2.0 * TEMSYS_SIN(TEMSYS_TWO_PI * (temsys_real_t)50.0 * ((temsys_real_t)k / fs));
        assert(sig_spectral_goertzel_push(&g_hit, x, &ready_hit) == TEMSYS_OK);
        assert(sig_spectral_goertzel_push(&g_miss, x, &ready_miss) == TEMSYS_OK);
    }
    assert(ready_hit == true);
    assert(ready_miss == true);

    temsys_real_t mag_hit = 0.0f;
    temsys_real_t mag_miss = 0.0f;
    assert(sig_spectral_goertzel_get_magnitude(&g_hit, &mag_hit) == TEMSYS_OK);
    assert(sig_spectral_goertzel_get_magnitude(&g_miss, &mag_miss) == TEMSYS_OK);
    assert((float)TEMSYS_FABS(mag_hit - (temsys_real_t)2.0) < 0.05f);
    assert((float)mag_miss < 0.05f);

    /* Goertzel DC scaling uses 1/N (not 2/N). */
    sig_spectral_goertzel_t g_dc;
    assert(sig_spectral_goertzel_init(&g_dc, (temsys_real_t)0.0, fs, n) == TEMSYS_OK);
    bool ready_dc = false;
    for (size_t k = 0u; k < n; ++k) {
        assert(sig_spectral_goertzel_push(&g_dc, (temsys_real_t)1.0, &ready_dc) == TEMSYS_OK);
    }
    temsys_real_t mag_dc = (temsys_real_t)0.0;
    assert(ready_dc && sig_spectral_goertzel_get_magnitude(&g_dc, &mag_dc) == TEMSYS_OK);
    assert((float)TEMSYS_FABS(mag_dc - (temsys_real_t)1.0) < 1e-4f);
    printf("PASS  test_goertzel_tone \xe2\x94\x82 hit=%.3f, miss=%.3f\n", (double)mag_hit, (double)mag_miss);
}

static void test_rfft_peak(void)
{
    enum { N = 64 };
    temsys_real_t work[SIG_SPECTRAL_RFFT_BUFFER_SIZE(N)];
    temsys_real_t samples[N];
    temsys_real_t mag[N / 2 + 1];
    const temsys_real_t fs = 640.0f; /* 10 Hz per bin */

    for (size_t k = 0u; k < N; ++k) {
        samples[k] = (temsys_real_t)1.5 * TEMSYS_SIN(TEMSYS_TWO_PI * (temsys_real_t)60.0 * ((temsys_real_t)k / fs));
    }

    sig_spectral_rfft_t rfft;
    assert(sig_spectral_rfft_init(&rfft, N, false, work) == TEMSYS_OK);
    assert(sig_spectral_rfft_compute(&rfft, samples, mag) == TEMSYS_OK);

    size_t peak_bin = 0u;
    temsys_real_t peak_freq = 0.0f;
    temsys_real_t peak_mag = 0.0f;
    assert(sig_spectral_rfft_peak_freq(mag, N, fs, &peak_bin, &peak_freq, &peak_mag) == TEMSYS_OK);
    assert(peak_bin == 6u);
    assert((float)TEMSYS_FABS(peak_freq - (temsys_real_t)60.0) < 1e-4f);
    assert((float)TEMSYS_FABS(peak_mag - (temsys_real_t)1.5) < 0.05f);

    /* Non-finite bin is rejected rather than returning NaN with TEMSYS_OK. */
    mag[1] = (temsys_real_t)NAN;
    assert(sig_spectral_rfft_peak_freq(mag, N, fs, &peak_bin, &peak_freq, &peak_mag) == TEMSYS_ERR_NON_FINITE);
    printf("PASS  test_rfft_peak     \xe2\x94\x82 bin=%zu, freq=%.1f Hz, mag=%.3f\n",
           peak_bin, (double)peak_freq, (double)peak_mag);
}

int main(void)
{
    printf("sig_spectral\n\xe2\x94\x80\xe2\x94\x80\xe2\x94\x80\xe2\x94\x80\xe2\x94\x80\xe2\x94\x80\xe2\x94\x80\xe2\x94\x80\xe2\x94\x80\xe2\x94\x80\xe2\x94\x80\xe2\x94\x80\n");
    test_goertzel_tone();
    test_rfft_peak();
    return 0;
}
