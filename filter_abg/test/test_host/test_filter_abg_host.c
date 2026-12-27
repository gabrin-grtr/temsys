/**
 * @file test_filter_abg_host.c
 * @brief Host unit tests for filter_abg.
 */

#include <stdio.h>
#include <assert.h>
#include <math.h>
#include "filter_abg.h"

static void test_invalid_arguments(void)
{
    filter_abg_storage_t storage;
    filter_abg_handle_t filter = NULL;
    temsys_real_t mem_buf[FILTER_ABG_BUFFER_SIZE(3)];
    filter_abg_config_t config = FILTER_ABG_CONFIG_DEFAULT(3, 0.01f, 0.5f, 0.2f, 0.05f, mem_buf);

    assert(filter_abg_init(NULL, &config, &filter) == TEMSYS_ERR_INVALID_ARG);
    assert(filter_abg_init(&storage, NULL, &filter) == TEMSYS_ERR_INVALID_ARG);
    assert(filter_abg_init(&storage, &config, NULL) == TEMSYS_ERR_INVALID_ARG);

    config.memory_buffer = NULL;
    assert(filter_abg_init(&storage, &config, &filter) == TEMSYS_ERR_INVALID_ARG);
    config.memory_buffer = mem_buf;

    config.dim = 0;
    assert(filter_abg_init(&storage, &config, &filter) == TEMSYS_ERR_INVALID_ARG);
    config.dim = 3;

    config.sample_period_s = 0.0f;
    assert(filter_abg_init(&storage, &config, &filter) == TEMSYS_ERR_INVALID_ARG);
    config.sample_period_s = 0.01f;

    config.direct.alpha = 1.2f;
    assert(filter_abg_init(&storage, &config, &filter) == TEMSYS_ERR_INVALID_ARG);

    printf("[PASS] test_invalid_arguments\n");
}

static void test_multidimensional_3d_tracking(void)
{
    filter_abg_storage_t storage;
    filter_abg_handle_t filter = NULL;
    temsys_real_t mem_buf[FILTER_ABG_BUFFER_SIZE(3)];
    const temsys_real_t dt = 0.01f;
    filter_abg_config_t config = FILTER_ABG_CONFIG_DEFAULT(3, dt, 0.5f, 0.25f, 0.05f, mem_buf);

    assert(filter_abg_init(&storage, &config, &filter) == TEMSYS_OK);
    assert(filter != NULL);

    const temsys_real_t true_acc[3] = { 1.0f, 2.0f, -0.5f };
    temsys_real_t pos[3], vel[3], acc[3];
    filter_abg_output_t out = {
        .position = pos,
        .velocity = vel,
        .acceleration = acc
    };

    for (int i = 0; i < 500; ++i) {
        temsys_real_t t = (temsys_real_t)i * dt;
        temsys_real_t raw_p[3] = {
            (temsys_real_t)0.5 * true_acc[0] * t * t,
            (temsys_real_t)0.5 * true_acc[1] * t * t,
            (temsys_real_t)0.5 * true_acc[2] * t * t
        };

        assert(filter_abg_process(filter, raw_p, &out) == TEMSYS_OK);
    }

    for (int ax = 0; ax < 3; ++ax) {
        assert(fabsf((float)(acc[ax] - true_acc[ax])) < 0.2f);
    }

    assert(filter_abg_deinit(filter) == TEMSYS_OK);
    printf("[PASS] test_multidimensional_3d_tracking (acc_x=%.3f, acc_y=%.3f, acc_z=%.3f)\n",
           acc[0], acc[1], acc[2]);
}

static void test_multidimensional_distinct_parameters(void)
{
    filter_abg_storage_t storage;
    filter_abg_handle_t filter = NULL;
    temsys_real_t mem_buf[FILTER_ABG_BUFFER_SIZE(3)];
    const temsys_real_t dt = 0.01f;

    const temsys_real_t alphas[3] = { 0.4f, 0.5f, 0.6f };
    const temsys_real_t betas[3]  = { 0.1f, 0.2f, 0.3f };
    const temsys_real_t gammas[3] = { 0.02f, 0.04f, 0.06f };

    filter_abg_config_t config = {
        .dim = 3,
        .mode = FILTER_ABG_INIT_DIRECT,
        .sample_period_s = dt,
        .direct = {
            .alpha_array = alphas,
            .beta_array = betas,
            .gamma_array = gammas
        },
        .memory_buffer = mem_buf
    };

    assert(filter_abg_init(&storage, &config, &filter) == TEMSYS_OK);
    assert(filter != NULL);

    temsys_real_t retrieved_a[3], retrieved_b[3], retrieved_g[3];
    assert(filter_abg_get_coefficients(filter, retrieved_a, retrieved_b, retrieved_g) == TEMSYS_OK);

    for (int i = 0; i < 3; ++i) {
        assert(fabsf((float)(retrieved_a[i] - alphas[i])) < 1e-6f);
        assert(fabsf((float)(retrieved_b[i] - betas[i])) < 1e-6f);
        assert(fabsf((float)(retrieved_g[i] - gammas[i])) < 1e-6f);
    }

    assert(filter_abg_deinit(filter) == TEMSYS_OK);
    printf("[PASS] test_multidimensional_distinct_parameters\n");
}

static void test_scalar_tracking_and_safety(void)
{
    filter_abg_storage_t storage;
    filter_abg_handle_t filter = NULL;
    temsys_real_t mem_buf[FILTER_ABG_BUFFER_SIZE(1)];
    const temsys_real_t dt = 0.01f;
    filter_abg_config_t config = FILTER_ABG_CONFIG_DEFAULT(1, dt, 0.5f, 0.25f, 0.05f, mem_buf);

    assert(filter_abg_init(&storage, &config, &filter) == TEMSYS_OK);
    assert(filter != NULL);

    assert(filter_abg_set_state_scalar(filter, 5.0f, 1.0f, 0.5f) == TEMSYS_OK);
    filter_abg_output_scalar_t out_scalar = {0};
    assert(filter_abg_get_state_scalar(filter, &out_scalar) == TEMSYS_OK);
    assert(fabsf((float)out_scalar.position - 5.0f) < 1e-5f);
    assert(fabsf((float)out_scalar.velocity - 1.0f) < 1e-5f);
    assert(fabsf((float)out_scalar.acceleration - 0.5f) < 1e-5f);

    /* Reject non-finite measurement without corrupting state. */
    assert(filter_abg_process_scalar(filter, (temsys_real_t)NAN, &out_scalar) == TEMSYS_ERR_NON_FINITE);
    temsys_fault_flags_t flags = TEMSYS_FAULT_NONE;
    assert(filter_abg_get_fault_flags(filter, &flags) == TEMSYS_OK);
    assert((flags & TEMSYS_FAULT_NON_FINITE_INPUT) != 0u);

    assert(filter_abg_reset(filter) == TEMSYS_OK);

    const temsys_real_t true_acc = 1.5f;
    for (int i = 0; i < 500; ++i) {
        temsys_real_t t = (temsys_real_t)i * dt;
        temsys_real_t raw_p = (temsys_real_t)0.5 * true_acc * t * t;
        assert(filter_abg_process_scalar(filter, raw_p, &out_scalar) == TEMSYS_OK);
    }

    assert(fabsf((float)(out_scalar.acceleration - true_acc)) < 0.2f);
    assert(filter_abg_deinit(filter) == TEMSYS_OK);
    printf("[PASS] test_scalar_tracking_and_safety (acc=%.3f)\n", out_scalar.acceleration);
}

static void test_partial_optional_outputs(void)
{
    filter_abg_storage_t storage;
    filter_abg_handle_t filter = NULL;
    temsys_real_t mem_buf[FILTER_ABG_BUFFER_SIZE(2)];
    filter_abg_config_t config = FILTER_ABG_CONFIG_DEFAULT(2, 0.01f, 0.5f, 0.2f, 0.05f, mem_buf);

    assert(filter_abg_init(&storage, &config, &filter) == TEMSYS_OK);

    temsys_real_t pos[2];
    filter_abg_output_t out_pos_only = {
        .position = pos,
        .velocity = NULL,
        .acceleration = NULL
    };

    temsys_real_t raw[2] = { 10.0f, 20.0f };
    assert(filter_abg_process(filter, raw, &out_pos_only) == TEMSYS_OK);
    assert(fabsf((float)pos[0] - 5.0f) < 1e-3f);

    /* Passing NULL for out_state still updates internal filter state. */
    assert(filter_abg_process(filter, raw, NULL) == TEMSYS_OK);

    assert(filter_abg_deinit(filter) == TEMSYS_OK);
    printf("[PASS] test_partial_optional_outputs\n");
}

#if TEMSYS_ENABLE_DYNAMIC_ALLOC
static void test_optional_dynamic_create(void)
{
    filter_abg_handle_t filter = NULL;
    filter_abg_config_t config = FILTER_ABG_CONFIG_DEFAULT(1, 0.01f, 0.5f, 0.2f, 0.05f, NULL);

    assert(filter_abg_create(&config, &filter) == TEMSYS_OK);
    filter_abg_output_scalar_t out = {0};
    assert(filter_abg_process_scalar(filter, 2.0f, &out) == TEMSYS_OK);
    assert(fabsf((float)out.position - 1.0f) < 1e-4f);
    assert(filter_abg_destroy(filter) == TEMSYS_OK);
    printf("[PASS] test_optional_dynamic_create\n");
}
#endif

int main(void)
{
    printf("--- Running Host Tests for N-D filter_abg ---\n");
    test_invalid_arguments();
    test_multidimensional_3d_tracking();
    test_multidimensional_distinct_parameters();
    test_scalar_tracking_and_safety();
    test_partial_optional_outputs();
#if TEMSYS_ENABLE_DYNAMIC_ALLOC
    test_optional_dynamic_create();
#endif
    printf("--- All N-D filter_abg host tests passed successfully! ---\n");
    return 0;
}
