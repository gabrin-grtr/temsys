/**
 * @file test_sig_spectral_mcu.c
 * @brief MCU unit tests for sig_spectral (Unity).
 */

#include "unity.h"
#include "sig_spectral.h"

TEST_CASE("sig_spectral goertzel and rfft init", "[sig][spectral]")
{
    sig_spectral_goertzel_t g;
    TEST_ASSERT_EQUAL(TEMSYS_OK, sig_spectral_goertzel_init(&g,
                                                            (temsys_real_t)50.0,
                                                            (temsys_real_t)400.0,
                                                            16u));
    bool ready = false;
    for (size_t i = 0u; i < 16u; ++i) {
        const temsys_real_t s = TEMSYS_SIN(TEMSYS_TWO_PI * (temsys_real_t)50.0 * (temsys_real_t)i / (temsys_real_t)400.0);
        TEST_ASSERT_EQUAL(TEMSYS_OK, sig_spectral_goertzel_push(&g, s, &ready));
    }
    TEST_ASSERT_TRUE(ready);
    temsys_real_t mag = (temsys_real_t)0.0;
    TEST_ASSERT_EQUAL(TEMSYS_OK, sig_spectral_goertzel_get_magnitude(&g, &mag));
    TEST_ASSERT_TRUE(mag > (temsys_real_t)1.0);

    sig_spectral_rfft_t rfft;
    temsys_real_t work[SIG_SPECTRAL_RFFT_BUFFER_SIZE(16)];
    TEST_ASSERT_EQUAL(TEMSYS_OK, sig_spectral_rfft_init(&rfft, 16u, false, work));
}
