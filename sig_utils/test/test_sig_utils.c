/**
 * @file test_sig_utils.c
 * @brief Unit tests for sig_utils.
 */

#include <stdio.h>
#include <assert.h>
#include <math.h>
#include "sig_utils.h"

static void test_conditioning_and_unwrap(void)
{
    assert((float)TEMSYS_FABS(sig_utils_clamp((temsys_real_t)15.0, -(temsys_real_t)10.0, (temsys_real_t)10.0) - (temsys_real_t)10.0) < 1e-6f);
    assert((float)TEMSYS_FABS(sig_utils_deadzone(0.4f, 0.5f)) < 1e-6f);
    assert((float)TEMSYS_FABS(sig_utils_deadzone((temsys_real_t)1.5, (temsys_real_t)0.5) - (temsys_real_t)1.0) < 1e-6f);
    assert((float)TEMSYS_FABS(sig_utils_deadzone(-(temsys_real_t)1.5, (temsys_real_t)0.5) - (-(temsys_real_t)1.0)) < 1e-6f);
    assert(isnan((double)sig_utils_deadzone((temsys_real_t)NAN, (temsys_real_t)0.5)));
    assert(!TEMSYS_ISFINITE(sig_utils_wrap_pi((temsys_real_t)INFINITY)));
    assert(!TEMSYS_ISFINITE(sig_utils_wrap_pi(-(temsys_real_t)INFINITY)));
    const temsys_real_t big_wrap = sig_utils_wrap_pi((temsys_real_t)1e9);
    assert(TEMSYS_ISFINITE(big_wrap) && big_wrap >= -TEMSYS_PI && big_wrap < TEMSYS_PI);
    const temsys_real_t big_env = sig_utils_envelope((temsys_real_t)1e25, (temsys_real_t)0.0);
    assert(TEMSYS_ISFINITE(big_env) && (float)TEMSYS_FABS(big_env - (temsys_real_t)1e25) / 1e25f < 1e-5f);
    assert(sig_utils_hysteresis_step(1.2f, 0.5f, 1.0f, false) == true);
    assert(sig_utils_hysteresis_step(0.7f, 0.5f, 1.0f, true) == true);
    assert(sig_utils_hysteresis_step(0.4f, 0.5f, 1.0f, true) == false);

    sig_utils_unwrap_t u;
    assert(sig_utils_unwrap_init(&u) == TEMSYS_OK);
    const temsys_real_t wrapped[4] = { 2.8f, 3.0f, -3.0f, -2.7f };
    temsys_real_t out = 0.0f;
    for (int i = 0; i < 4; ++i) {
        assert(sig_utils_unwrap_step(&u, wrapped[i], &out) == TEMSYS_OK);
    }
    assert((float)TEMSYS_FABS(out - (TEMSYS_TWO_PI - (temsys_real_t)2.7)) < 1e-4f);
    assert(sig_utils_unwrap_step(&u, (temsys_real_t)NAN, &out) == TEMSYS_ERR_NON_FINITE);

    /* Multi-turn unwrap preserves precision over 20,000 steps. */
    assert(sig_utils_unwrap_reset(&u) == TEMSYS_OK);
    for (int k = 0; k <= 20000; ++k) {
        const temsys_real_t w = sig_utils_wrap_pi((temsys_real_t)k * (temsys_real_t)0.37);
        assert(sig_utils_unwrap_step(&u, w, &out) == TEMSYS_OK);
    }
    assert((float)TEMSYS_FABS(out - (temsys_real_t)7400.0) < 0.05f);
    printf("PASS  test_conditioning_and_unwrap\n");
}

static void test_stats_and_cusum(void)
{
    sig_utils_stats_t s;
    assert(sig_utils_stats_init(&s) == TEMSYS_OK);
    const temsys_real_t data[4] = { 2.0f, 4.0f, 4.0f, 6.0f };
    for (int i = 0; i < 4; ++i) {
        assert(sig_utils_stats_update(&s, data[i]) == TEMSYS_OK);
    }
    sig_utils_stats_summary_t sum;
    assert(sig_utils_stats_get(&s, &sum) == TEMSYS_OK);
    assert(sum.count == 4u);
    assert((float)TEMSYS_FABS(sum.mean - (temsys_real_t)4.0) < 1e-5f);
    assert((float)TEMSYS_FABS(sum.variance - ((temsys_real_t)8.0 / (temsys_real_t)3.0)) < 1e-4f);
    assert((float)TEMSYS_FABS(sum.min_val - (temsys_real_t)2.0) < 1e-5f);
    assert((float)TEMSYS_FABS(sum.max_val - (temsys_real_t)6.0) < 1e-5f);

    /* Large finite samples remain overflow-safe in RMS calculation. */
    assert(sig_utils_stats_reset(&s) == TEMSYS_OK);
    assert(sig_utils_stats_update(&s, (temsys_real_t)1e25) == TEMSYS_OK);
    assert(sig_utils_stats_get(&s, &sum) == TEMSYS_OK);
    assert(TEMSYS_ISFINITE(sum.rms));

    sig_utils_cusum_t c;
    assert(sig_utils_cusum_init(&c, 0.0f, 0.2f, 2.0f) == TEMSYS_OK);
    int ev = 0;
    for (int i = 0; i < 5; ++i) {
        assert(sig_utils_cusum_update(&c, 0.1f, &ev) == TEMSYS_OK);
        assert(ev == 0);
    }
    int triggered = 0;
    for (int i = 0; i < 10; ++i) {
        assert(sig_utils_cusum_update(&c, 1.0f, &ev) == TEMSYS_OK);
        if (ev == 1) {
            triggered = 1;
            break;
        }
    }
    assert(triggered == 1);
    printf("PASS  test_stats_and_cusum\n");
}

static void test_voter_and_iq(void)
{
    const sig_utils_voter_config_t cfg = {
        .mode = SIG_UTILS_VOTER_WEIGHTED,
        .max_spread = 1.0f
    };
    const temsys_real_t vals[3] = { 10.0f, 10.2f, 25.0f };
    const temsys_real_t vars[3] = { 1.0f, 1.0f, 1.0f };
    temsys_real_t voted = 0.0f;
    temsys_fault_flags_t flags = TEMSYS_FAULT_NONE;

    assert(sig_utils_vote(&cfg, vals, vars, 3u, &voted, &flags) == TEMSYS_OK);
    assert((float)TEMSYS_FABS(voted - (temsys_real_t)10.1) < 1e-4f);
    assert((flags & TEMSYS_FAULT_OUT_OF_RANGE) != 0u);

    /* Instantaneous frequency from rotating I/Q vector at 10 Hz. */
    sig_utils_unwrap_t u;
    assert(sig_utils_unwrap_init(&u) == TEMSYS_OK);
    const temsys_real_t dt = 0.005f;
    temsys_real_t freq = 0.0f;
    for (int k = 0; k < 20; ++k) {
        const temsys_real_t ph = TEMSYS_TWO_PI * (temsys_real_t)10.0 * ((temsys_real_t)k * dt);
        const temsys_real_t iv = TEMSYS_COS(ph);
        const temsys_real_t qv = TEMSYS_SIN(ph);
        assert((float)TEMSYS_FABS(sig_utils_envelope(iv, qv) - (temsys_real_t)1.0) < 1e-5f);
        assert(sig_utils_inst_freq_step(&u, iv, qv, dt, &freq) == TEMSYS_OK);
    }
    assert((float)TEMSYS_FABS(freq - (temsys_real_t)10.0) < 1e-3f);
    printf("PASS  test_voter_and_iq\n");
}

int main(void)
{
    printf("sig_utils\n\xe2\x94\x80\xe2\x94\x80\xe2\x94\x80\xe2\x94\x80\xe2\x94\x80\xe2\x94\x80\xe2\x94\x80\xe2\x94\x80\xe2\x94\x80\n");
    test_conditioning_and_unwrap();
    test_stats_and_cusum();
    test_voter_and_iq();
    return 0;
}
