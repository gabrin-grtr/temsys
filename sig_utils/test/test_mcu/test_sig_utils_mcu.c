/**
 * @file test_sig_utils_mcu.c
 * @brief MCU unit tests for sig_utils (Unity).
 */

#include "unity.h"
#include "sig_utils.h"

TEST_CASE("sig_utils clamp stats and voter", "[sig][utils]")
{
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 5.0f, (float)sig_utils_clamp((temsys_real_t)9.0, (temsys_real_t)0.0, (temsys_real_t)5.0));

    sig_utils_stats_t stats;
    sig_utils_stats_summary_t summary;
    TEST_ASSERT_EQUAL(TEMSYS_OK, sig_utils_stats_init(&stats));
    TEST_ASSERT_EQUAL(TEMSYS_OK, sig_utils_stats_update(&stats, (temsys_real_t)2.0));
    TEST_ASSERT_EQUAL(TEMSYS_OK, sig_utils_stats_update(&stats, (temsys_real_t)4.0));
    TEST_ASSERT_EQUAL(TEMSYS_OK, sig_utils_stats_get(&stats, &summary));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 3.0f, (float)summary.mean);

    const sig_utils_voter_config_t vcfg = {
        .mode = SIG_UTILS_VOTER_MEDIAN,
        .max_spread = (temsys_real_t)0.0
    };
    const temsys_real_t vals[3] = { (temsys_real_t)10.0, (temsys_real_t)50.0, (temsys_real_t)10.2 };
    temsys_real_t voted = (temsys_real_t)0.0;
    TEST_ASSERT_EQUAL(TEMSYS_OK, sig_utils_vote(&vcfg, vals, NULL, 3u, &voted, NULL));
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 10.2f, (float)voted);
}
