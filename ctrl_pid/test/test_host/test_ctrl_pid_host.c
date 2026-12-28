/**
 * @file test_ctrl_pid_host.c
 * @brief Host unit tests for ctrl_pid.
 */

#include <stdio.h>
#include <assert.h>
#include <math.h>
#include "ctrl_pid.h"
#include "../../src/ctrl_pid_priv.h"

static void test_invalid_arguments(void)
{
    ctrl_pid_storage_t storage;
    ctrl_pid_handle_t pid = NULL;
    temsys_real_t mem_buf[CTRL_PID_BUFFER_SIZE(2)];
    ctrl_pid_config_t config = {
        .dim = 2,
        .kp = 1.0f,
        .ki = 0.5f,
        .kd = 0.1f,
        .sample_period_s = 0.01f,
        .out_min = -100.0f,
        .out_max = 100.0f,
        .memory_buffer = mem_buf
    };

    assert(ctrl_pid_init(NULL, &config, &pid) == TEMSYS_ERR_INVALID_ARG);
    assert(ctrl_pid_init(&storage, NULL, &pid) == TEMSYS_ERR_INVALID_ARG);
    assert(ctrl_pid_init(&storage, &config, NULL) == TEMSYS_ERR_INVALID_ARG);

    config.memory_buffer = NULL;
    assert(ctrl_pid_init(&storage, &config, &pid) == TEMSYS_ERR_INVALID_ARG);
    config.memory_buffer = mem_buf;

    config.dim = 0;
    assert(ctrl_pid_init(&storage, &config, &pid) == TEMSYS_ERR_INVALID_ARG);
    config.dim = 2;

    config.sample_period_s = 0.0f;
    assert(ctrl_pid_init(&storage, &config, &pid) == TEMSYS_ERR_INVALID_ARG);
    config.sample_period_s = 0.01f;

    config.out_min = 100.0f;
    config.out_max = -100.0f;
    assert(ctrl_pid_init(&storage, &config, &pid) == TEMSYS_ERR_INVALID_ARG);

    printf("[PASS] test_invalid_arguments\n");
}

static void test_anti_windup_clamping_scalar(void)
{
    ctrl_pid_storage_t storage;
    ctrl_pid_handle_t pid = NULL;
    temsys_real_t mem_buf[CTRL_PID_BUFFER_SIZE(1)];
    ctrl_pid_config_t config = {
        .dim = 1,
        .kp = 1.0f,
        .ki = 10.0f,
        .kd = 0.0f,
        .sample_period_s = 0.01f,
        .out_min = -50.0f,
        .out_max = 50.0f,
        .memory_buffer = mem_buf
    };

    assert(ctrl_pid_init(&storage, &config, &pid) == TEMSYS_OK);
    assert(pid != NULL);

    temsys_real_t u = 0.0f;
    for (int i = 0; i < 500; ++i) {
        assert(ctrl_pid_process_scalar(pid, 1000.0f, 0.0f, 0.0f, NULL, &u) == TEMSYS_OK);
        assert(u <= (temsys_real_t)50.0);
    }

    temsys_real_t integral = 0.0f;
    bool saturated = false;
    assert(ctrl_pid_get_integral(pid, 0, &integral) == TEMSYS_OK);
    assert(ctrl_pid_is_saturated(pid, 0, &saturated) == TEMSYS_OK);
    assert(integral <= (temsys_real_t)50.0);
    assert(saturated == true);

    assert(ctrl_pid_process_scalar(pid, -1000.0f, 0.0f, 0.0f, NULL, &u) == TEMSYS_OK);
    assert(u <= (temsys_real_t)50.0);

    assert(ctrl_pid_deinit(pid) == TEMSYS_OK);
    printf("[PASS] test_anti_windup_clamping_scalar\n");
}

static void test_multidimensional_3d_control(void)
{
    ctrl_pid_storage_t storage;
    ctrl_pid_handle_t pid = NULL;
    temsys_real_t mem_buf[CTRL_PID_BUFFER_SIZE(3)];
    ctrl_pid_config_t config = {
        .dim = 3,
        .kp = 2.0f,
        .ki = 1.0f,
        .kd = 0.05f,
        .sample_period_s = 0.01f,
        .out_min = -100.0f,
        .out_max = 100.0f,
        .memory_buffer = mem_buf
    };

    assert(ctrl_pid_init(&storage, &config, &pid) == TEMSYS_OK);
    assert(pid != NULL);

    temsys_real_t sp[3] = { 10.0f, 20.0f, 30.0f };
    temsys_real_t meas[3] = { 0.0f, 0.0f, 0.0f };
    temsys_real_t u[3] = { 0 };

    assert(ctrl_pid_process(pid, sp, meas, NULL, NULL, u) == TEMSYS_OK);
    assert((float)TEMSYS_FABS(u[0] - (temsys_real_t)20.0) < 0.05f);
    assert((float)TEMSYS_FABS(u[1] - (temsys_real_t)40.0) < 0.05f);
    assert((float)TEMSYS_FABS(u[2] - (temsys_real_t)60.0) < 0.05f);

    assert(ctrl_pid_process(pid, sp, meas, NULL, NULL, u) == TEMSYS_OK);
    assert((float)TEMSYS_FABS(u[0] - (temsys_real_t)20.1) < 0.05f);
    assert((float)TEMSYS_FABS(u[1] - (temsys_real_t)40.2) < 0.05f);
    assert((float)TEMSYS_FABS(u[2] - (temsys_real_t)60.3) < 0.05f);

    temsys_real_t last_u2 = 0.0f;
    assert(ctrl_pid_get_last_output(pid, 2, &last_u2) == TEMSYS_OK);
    assert((float)TEMSYS_FABS(last_u2 - u[2]) < 1e-6f);

    assert(ctrl_pid_deinit(pid) == TEMSYS_OK);
    printf("[PASS] test_multidimensional_3d_control\n");
}

static void test_multidimensional_distinct_parameters(void)
{
    ctrl_pid_storage_t storage;
    ctrl_pid_handle_t pid = NULL;
    temsys_real_t mem_buf[CTRL_PID_BUFFER_SIZE(3)];
    const temsys_real_t kps[3] = { 1.0f, 5.0f, 10.0f };
    const temsys_real_t kis[3] = { 0.0f, 0.0f, 0.0f };
    const temsys_real_t kds[3] = { 0.0f, 0.0f, 0.0f };
    const temsys_real_t out_mins[3] = { -10.0f, -50.0f, -100.0f };
    const temsys_real_t out_maxs[3] = {  10.0f,  50.0f,  100.0f };

    ctrl_pid_config_t config = {
        .dim = 3,
        .sample_period_s = 0.01f,
        .kp_array = kps,
        .ki_array = kis,
        .kd_array = kds,
        .out_min_array = out_mins,
        .out_max_array = out_maxs,
        .memory_buffer = mem_buf
    };

    assert(ctrl_pid_init(&storage, &config, &pid) == TEMSYS_OK);
    assert(pid != NULL);

    temsys_real_t sp[3] = { 10.0f, 10.0f, 10.0f };
    temsys_real_t meas[3] = { 0.0f, 0.0f, 0.0f };
    temsys_real_t u[3] = { 0 };

    assert(ctrl_pid_process(pid, sp, meas, NULL, NULL, u) == TEMSYS_OK);
    assert((float)TEMSYS_FABS(u[0] - (temsys_real_t)10.0) < 1e-4f);
    assert((float)TEMSYS_FABS(u[1] - (temsys_real_t)50.0) < 1e-4f);
    assert((float)TEMSYS_FABS(u[2] - (temsys_real_t)100.0) < 1e-4f);

    assert(ctrl_pid_set_gains_channel(pid, 0, 2.0f, 0.0f, 0.0f) == TEMSYS_OK);
    assert((float)TEMSYS_FABS(pid->kp[0] - (temsys_real_t)2.0) < 1e-6f);
    assert((float)TEMSYS_FABS(pid->kp[1] - (temsys_real_t)5.0) < 1e-6f);

    assert(ctrl_pid_deinit(pid) == TEMSYS_OK);
    printf("[PASS] test_multidimensional_distinct_parameters\n");
}

static void test_safety_and_rate_limiter(void)
{
    ctrl_pid_storage_t storage;
    ctrl_pid_handle_t pid = NULL;
    temsys_real_t mem_buf[CTRL_PID_BUFFER_SIZE(1)];
    ctrl_pid_config_t config = {
        .dim = 1,
        .kp = 10.0f,
        .ki = 1.0f,
        .kd = 0.0f,
        .sample_period_s = 0.01f,
        .out_min = -100.0f,
        .out_max = 100.0f,
        .max_rate_per_s = 500.0f, /* Max delta: 5.0 per step. */
        .safe_output = -1.0f,
        .memory_buffer = mem_buf
    };

    assert(ctrl_pid_init(&storage, &config, &pid) == TEMSYS_OK);

    temsys_real_t u = 0.0f;
    assert(ctrl_pid_process_scalar(pid, 1.0f, 0.0f, 0.0f, NULL, &u) == TEMSYS_OK);
    assert((float)TEMSYS_FABS(u - (temsys_real_t)10.0) < 1e-4f);

    /* Slew-rate limit clamps delta to +5.0 per step. */
    assert(ctrl_pid_process_scalar(pid, 10.0f, 0.0f, 0.0f, NULL, &u) == TEMSYS_OK);
    assert((float)TEMSYS_FABS(u - (temsys_real_t)15.0) < 1e-4f);

    temsys_fault_flags_t flags = TEMSYS_FAULT_NONE;
    assert(ctrl_pid_get_fault_flags(pid, &flags) == TEMSYS_OK);
    assert((flags & TEMSYS_FAULT_RATE_LIMITED) != 0u);

    assert(ctrl_pid_process_scalar(pid, 10.0f, NAN, 0.0f, NULL, &u) == TEMSYS_ERR_NON_FINITE);
    assert((float)TEMSYS_FABS(u - (-(temsys_real_t)1.0)) < 1e-6f);
    assert(ctrl_pid_get_fault_flags(pid, &flags) == TEMSYS_OK);
    assert((flags & TEMSYS_FAULT_NON_FINITE_INPUT) != 0u);

    assert(ctrl_pid_enter_safe_state(pid) == TEMSYS_OK);
    assert(ctrl_pid_process_scalar(pid, 5.0f, 0.0f, 0.0f, NULL, &u) == TEMSYS_ERR_FAULT_ACTIVE);
    assert((float)TEMSYS_FABS(u - (-(temsys_real_t)1.0)) < 1e-6f);

    assert(ctrl_pid_clear_safe_state(pid) == TEMSYS_OK);
    assert(ctrl_pid_clear_fault_flags(pid) == TEMSYS_OK);
    assert(ctrl_pid_get_fault_flags(pid, &flags) == TEMSYS_OK);
    assert(flags == TEMSYS_FAULT_NONE);

    assert(ctrl_pid_deinit(pid) == TEMSYS_OK);
    printf("[PASS] test_safety_and_rate_limiter\n");
}

#if TEMSYS_ENABLE_DYNAMIC_ALLOC
static void test_optional_dynamic_create(void)
{
    ctrl_pid_handle_t pid = NULL;
    ctrl_pid_config_t config = {
        .dim = 1,
        .kp = 1.0f,
        .ki = 0.0f,
        .kd = 0.0f,
        .sample_period_s = 0.01f,
        .out_min = -10.0f,
        .out_max = 10.0f,
        .memory_buffer = NULL
    };

    assert(ctrl_pid_create(&config, &pid) == TEMSYS_OK);
    temsys_real_t u = 0.0f;
    assert(ctrl_pid_process_scalar(pid, 3.0f, 1.0f, 0.0f, NULL, &u) == TEMSYS_OK);
    assert((float)TEMSYS_FABS(u - (temsys_real_t)2.0) < 1e-5f);
    assert(ctrl_pid_destroy(pid) == TEMSYS_OK);
    printf("[PASS] test_optional_dynamic_create\n");
}
#endif

static void test_minimal_default_config(void)
{
    ctrl_pid_storage_t storage;
    ctrl_pid_handle_t pid = NULL;
    temsys_real_t mem_buf[CTRL_PID_BUFFER_SIZE(1)];
    ctrl_pid_config_t config = CTRL_PID_CONFIG_DEFAULT(1, 0.01f, 2.0f, 0.0f, 0.0f, mem_buf);

    assert(ctrl_pid_init(&storage, &config, &pid) == TEMSYS_OK);

    temsys_real_t u = 0.0f;
    assert(ctrl_pid_process_scalar(pid, 1000.0f, 0.0f, 0.0f, NULL, &u) == TEMSYS_OK);
    assert((float)TEMSYS_FABS(u - (temsys_real_t)2000.0) < 1e-3f);

    bool sat = true;
    assert(ctrl_pid_is_saturated(pid, 0, &sat) == TEMSYS_OK);
    assert(sat == false);

    assert(ctrl_pid_deinit(pid) == TEMSYS_OK);
    printf("[PASS] test_minimal_default_config\n");
}

static void test_integral_limits(void)
{
    ctrl_pid_storage_t storage;
    ctrl_pid_handle_t pid = NULL;
    temsys_real_t mem_buf[CTRL_PID_BUFFER_SIZE(1)];
    ctrl_pid_config_t config = {
        .dim = 1,
        .sample_period_s = 0.1f,
        .kp = 0.0f,
        .ki = 10.0f,
        .kd = 0.0f,
        .out_min = -100.0f,
        .out_max = 100.0f,
        .integral_min = -3.0f,
        .integral_max = 4.0f,
        .memory_buffer = mem_buf
    };

    assert(ctrl_pid_init(&storage, &config, &pid) == TEMSYS_OK);

    temsys_real_t u = 0.0f;
    for (int i = 0; i < 20; ++i) {
        assert(ctrl_pid_process_scalar(pid, 5.0f, 0.0f, 0.0f, NULL, &u) == TEMSYS_OK);
    }

    temsys_real_t integ = 0.0f;
    assert(ctrl_pid_get_integral(pid, 0, &integ) == TEMSYS_OK);
    assert((float)TEMSYS_FABS(integ - (temsys_real_t)4.0) < 1e-5f);

    assert(ctrl_pid_set_integral_limits(pid, -2.0f, 2.0f) == TEMSYS_OK);
    assert(ctrl_pid_get_integral(pid, 0, &integ) == TEMSYS_OK);
    assert((float)TEMSYS_FABS(integ - (temsys_real_t)2.0) < 1e-5f);

    assert(ctrl_pid_deinit(pid) == TEMSYS_OK);
    printf("[PASS] test_integral_limits\n");
}

static void test_bumpless_transfer(void)
{
    ctrl_pid_storage_t storage;
    ctrl_pid_handle_t pid = NULL;
    temsys_real_t mem_buf[CTRL_PID_BUFFER_SIZE(1)];
    ctrl_pid_config_t config = {
        .dim = 1,
        .sample_period_s = 0.01f,
        .kp = 2.0f,
        .ki = 1.0f,
        .kd = 0.5f,
        .out_min = -20.0f,
        .out_max = 20.0f,
        .memory_buffer = mem_buf
    };

    assert(ctrl_pid_init(&storage, &config, &pid) == TEMSYS_OK);
    assert(ctrl_pid_set_mode(pid, CTRL_PID_MODE_MANUAL) == TEMSYS_OK);

    ctrl_pid_mode_t mode = CTRL_PID_MODE_AUTO;
    assert(ctrl_pid_get_mode(pid, &mode) == TEMSYS_OK);
    assert(mode == CTRL_PID_MODE_MANUAL);

    const temsys_real_t u_man = 7.5f;
    const temsys_real_t sp = 10.0f;
    const temsys_real_t y = 8.0f;
    assert(ctrl_pid_track_output(pid, &u_man, &sp, &y) == TEMSYS_OK);

    temsys_real_t u = 0.0f;
    assert(ctrl_pid_process_scalar(pid, sp, y, 0.0f, NULL, &u) == TEMSYS_OK);
    assert((float)TEMSYS_FABS(u - u_man) < 1e-5f);

    assert(ctrl_pid_set_mode(pid, CTRL_PID_MODE_AUTO) == TEMSYS_OK);
    assert(ctrl_pid_process_scalar(pid, sp, y, 0.0f, NULL, &u) == TEMSYS_OK);
    assert((float)TEMSYS_FABS(u - u_man) < 1e-5f);

    assert(ctrl_pid_deinit(pid) == TEMSYS_OK);
    printf("[PASS] test_bumpless_transfer\n");
}

static void test_stale_and_range_faults(void)
{
    ctrl_pid_storage_t storage;
    ctrl_pid_handle_t pid = NULL;
    temsys_real_t mem_buf[CTRL_PID_BUFFER_SIZE(1)];
    ctrl_pid_config_t config = {
        .dim = 1,
        .sample_period_s = 0.01f,
        .kp = 1.0f,
        .ki = 0.0f,
        .kd = 0.0f,
        .out_min = -10.0f,
        .out_max = 10.0f,
        .safe_output = -1.5f,
        .meas_min = -5.0f,
        .meas_max = 5.0f,
        .stale_sample_limit = 3u,
        .stale_sample_epsilon = 1e-4f,
        .auto_safe_on_fault = true,
        .memory_buffer = mem_buf
    };

    assert(ctrl_pid_init(&storage, &config, &pid) == TEMSYS_OK);

    temsys_real_t u = 0.0f;
    /* Sample 1 sets baseline; samples 2, 3, 4 hit stale limit 3. */
    assert(ctrl_pid_process_scalar(pid, 1.0f, 2.0f, 0.0f, NULL, &u) == TEMSYS_OK);
    assert(ctrl_pid_process_scalar(pid, 1.0f, 2.0f, 0.0f, NULL, &u) == TEMSYS_OK);
    assert(ctrl_pid_process_scalar(pid, 1.0f, 2.0f, 0.0f, NULL, &u) == TEMSYS_OK);
    assert(ctrl_pid_process_scalar(pid, 1.0f, 2.0f, 0.0f, NULL, &u) == TEMSYS_ERR_FAULT_ACTIVE);
    assert((float)TEMSYS_FABS(u - (-(temsys_real_t)1.5)) < 1e-5f);

    temsys_fault_flags_t flags = TEMSYS_FAULT_NONE;
    assert(ctrl_pid_get_fault_flags(pid, &flags) == TEMSYS_OK);
    assert((flags & TEMSYS_FAULT_STALE_SAMPLE) != 0u);
    assert((flags & TEMSYS_FAULT_SAFE_STATE) != 0u);

    /* Explicit recovery. */
    assert(ctrl_pid_clear_safe_state(pid) == TEMSYS_OK);
    assert(ctrl_pid_clear_fault_flags(pid) == TEMSYS_OK);

    /* Out-of-range measurement. */
    assert(ctrl_pid_process_scalar(pid, 1.0f, 9.0f, 0.0f, NULL, &u) == TEMSYS_ERR_FAULT_ACTIVE);
    assert((float)TEMSYS_FABS(u - (-(temsys_real_t)1.5)) < 1e-5f);
    assert(ctrl_pid_get_fault_flags(pid, &flags) == TEMSYS_OK);
    assert((flags & TEMSYS_FAULT_OUT_OF_RANGE) != 0u);
    assert((flags & TEMSYS_FAULT_SAFE_STATE) != 0u);

    assert(ctrl_pid_deinit(pid) == TEMSYS_OK);
    printf("[PASS] test_stale_and_range_faults\n");
}

int main(void)
{
    printf("--- Running Host Tests for N-D ctrl_pid ---\n");
    test_invalid_arguments();
    test_anti_windup_clamping_scalar();
    test_multidimensional_3d_control();
    test_multidimensional_distinct_parameters();
    test_safety_and_rate_limiter();
    test_minimal_default_config();
    test_integral_limits();
    test_bumpless_transfer();
    test_stale_and_range_faults();
#if TEMSYS_ENABLE_DYNAMIC_ALLOC
    test_optional_dynamic_create();
#endif
    printf("--- All N-D ctrl_pid host tests passed successfully! ---\n");
    return 0;
}
