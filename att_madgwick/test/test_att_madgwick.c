/**
 * @file test_att_madgwick.c
 * @brief Unit tests for att_madgwick.
 */

#include <stdio.h>
#include <assert.h>
#include <math.h>
#include "att_madgwick.h"

static void test_invalid_arguments(void)
{
    att_madgwick_storage_t storage;
    att_madgwick_handle_t handle = NULL;
    att_madgwick_config_t config = ATT_MADGWICK_CONFIG_DEFAULT(0.01f);

    assert(att_madgwick_init(NULL, &config, &handle) == TEMSYS_ERR_INVALID_ARG);
    assert(att_madgwick_init(&storage, NULL, &handle) == TEMSYS_ERR_INVALID_ARG);
    assert(att_madgwick_init(&storage, &config, NULL) == TEMSYS_ERR_INVALID_ARG);

    config.sample_period_s = 0.0f;
    assert(att_madgwick_init(&storage, &config, &handle) == TEMSYS_ERR_INVALID_ARG);
    config.sample_period_s = 0.01f;

    config.beta = -0.1f;
    assert(att_madgwick_init(&storage, &config, &handle) == TEMSYS_ERR_INVALID_ARG);
    config.beta = 0.1f;

    /* Left-handed reflection remap (det = -1) must be rejected. */
    config.remap.x_axis = (att_madgwick_axis_rule_t){ ATT_MADGWICK_AXIS_X, -1 };
    config.remap.y_axis = (att_madgwick_axis_rule_t){ ATT_MADGWICK_AXIS_Y, 1 };
    config.remap.z_axis = (att_madgwick_axis_rule_t){ ATT_MADGWICK_AXIS_Z, 1 };
    assert(att_madgwick_init(&storage, &config, &handle) == TEMSYS_ERR_INVALID_ARG);

    printf("PASS  test_invalid_arguments\n");
}

static void test_axis_remapping(void)
{
    att_madgwick_axis_remap_t remap = {
        .x_axis = { .source_axis = ATT_MADGWICK_AXIS_Y, .sign = 1 },
        .y_axis = { .source_axis = ATT_MADGWICK_AXIS_X, .sign = -1 },
        .z_axis = { .source_axis = ATT_MADGWICK_AXIS_Z, .sign = 1 }
    };

    const temsys_real_t in[3] = { 1.0f, 2.0f, 3.0f };
    temsys_real_t out[3] = { 0 };

    assert(att_madgwick_remap_vector(&remap, in, out) == TEMSYS_OK);
    assert((float)TEMSYS_FABS(out[0] - (temsys_real_t)2.0) < 1e-6f);
    assert((float)TEMSYS_FABS(out[1] - (temsys_real_t)-1.0) < 1e-6f);
    assert((float)TEMSYS_FABS(out[2] - (temsys_real_t)3.0) < 1e-6f);

    printf("PASS  test_axis_remapping\n");
}

static void test_static_leveling_and_defaults(void)
{
    att_madgwick_storage_t storage;
    att_madgwick_handle_t handle = NULL;
    /* Zero-initialized beta and remap default to 0.1 and identity (+X, +Y, +Z). */
    att_madgwick_config_t config = ATT_MADGWICK_CONFIG_DEFAULT(0.01f);

    assert(att_madgwick_init(&storage, &config, &handle) == TEMSYS_OK);
    assert(handle != NULL);

    for (int i = 0; i < 200; ++i) {
        assert(att_madgwick_update_6dof(handle, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f) == TEMSYS_OK);
    }

    att_euler_t euler;
    assert(att_madgwick_get_euler_deg(handle, &euler) == TEMSYS_OK);
    assert((float)TEMSYS_FABS(euler.roll) < 1.0f);
    assert((float)TEMSYS_FABS(euler.pitch) < 1.0f);

    /* Reject non-finite sensor sample without corrupting quaternion state. */
    assert(att_madgwick_update_6dof(handle, (temsys_real_t)NAN, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f) == TEMSYS_ERR_NON_FINITE);
    temsys_fault_flags_t flags = TEMSYS_FAULT_NONE;
    assert(att_madgwick_get_fault_flags(handle, &flags) == TEMSYS_OK);
    assert((flags & TEMSYS_FAULT_NON_FINITE_INPUT) != 0u);

    assert(att_madgwick_deinit(handle) == TEMSYS_OK);
    printf("PASS  test_static_leveling_and_defaults \xe2\x94\x82 roll=%.2f deg, pitch=%.2f deg\n",
           (double)euler.roll, (double)euler.pitch);
}

#if TEMSYS_ENABLE_DYNAMIC_ALLOC
static void test_optional_dynamic_create(void)
{
    att_madgwick_handle_t handle = NULL;
    att_madgwick_config_t config = ATT_MADGWICK_CONFIG_DEFAULT(0.01f);

    assert(att_madgwick_create(&config, &handle) == TEMSYS_OK);
    assert(att_madgwick_update_6dof(handle, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f) == TEMSYS_OK);
    assert(att_madgwick_destroy(handle) == TEMSYS_OK);
    printf("PASS  test_optional_dynamic_create\n");
}
#endif

int main(void)
{
    printf("att_madgwick\n\xe2\x94\x80\xe2\x94\x80\xe2\x94\x80\xe2\x94\x80\xe2\x94\x80\xe2\x94\x80\xe2\x94\x80\xe2\x94\x80\xe2\x94\x80\xe2\x94\x80\xe2\x94\x80\xe2\x94\x80\n");
    test_invalid_arguments();
    test_axis_remapping();
    test_static_leveling_and_defaults();
#if TEMSYS_ENABLE_DYNAMIC_ALLOC
    test_optional_dynamic_create();
#endif
    return 0;
}
