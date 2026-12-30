/**
 * @file ctrl_pid.h
 * @brief Parallel PID controller with anti-windup and safety limits.
 *
 * Control law per channel at sample k:
 *   e[k] = r[k] - y[k]
 *   P[k] = kp * e[k]
 *   D[k] = -kd * (y[k] - y[k-1]) / dt
 *   u[k] = clamp(P[k] + I[k-1] + D[k] + ff[k], out_min, out_max)
 *   I[k] = clamp(I[k-1] + ki * e[k] * dt, integral_min, integral_max)
 *
 * Integration pauses when u[k] saturates in the same direction as e[k].
 * Passing observer_derivatives replaces the finite-difference term in D[k].
 */

#pragma once

#include "temsys_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Number of temsys_real_t elements required in config->memory_buffer. */
#define CTRL_PID_BUFFER_SIZE(dim) ((dim) * 9u)
/* Default initializer. Saturation and rate limiting start disabled. */
#define CTRL_PID_CONFIG_DEFAULT(dim_val, dt_s, kp_val, ki_val, kd_val, buf_ptr) \
    {                                                                           \
        .dim = (dim_val),                                                       \
        .sample_period_s = (dt_s),                                              \
        .kp = (kp_val),                                                         \
        .ki = (ki_val),                                                         \
        .kd = (kd_val),                                                         \
        .memory_buffer = (buf_ptr)                                              \
    }

/* Operating mode for manual and automatic transfers. */
typedef enum {
    CTRL_PID_MODE_AUTO = 0,
    CTRL_PID_MODE_MANUAL = 1
} ctrl_pid_mode_t;

/* Opaque caller-allocated instance storage. */
typedef struct {
    size_t dim;                         /**< Channel count, greater than 0 */

    /* Optional per-channel arrays. When NULL, the scalar value applies to all channels. */
    const temsys_real_t *kp_array;      /**< Proportional gains [ctrl/meas], size dim, may be NULL */
    const temsys_real_t *ki_array;      /**< Integral gains [ctrl/(meas·s)], size dim, may be NULL */
    const temsys_real_t *kd_array;      /**< Derivative gains [ctrl·s/meas], size dim, may be NULL */
    const temsys_real_t *out_min_array; /**< Lower output limits [ctrl], size dim, may be NULL */
    const temsys_real_t *out_max_array; /**< Upper output limits [ctrl], size dim, may be NULL */

    /* Caller buffer of CTRL_PID_BUFFER_SIZE(dim) temsys_real_t elements.
     * Required for ctrl_pid_init. Optional in ctrl_pid_create. */
    temsys_real_t *memory_buffer;

    temsys_real_t sample_period_s;      /**< Sampling period [s], greater than 0 */
    temsys_real_t kp;                   /**< Scalar proportional gain [ctrl/meas] */
    temsys_real_t ki;                   /**< Scalar integral gain [ctrl/(meas·s)] */
    temsys_real_t kd;                   /**< Scalar derivative gain [ctrl·s/meas] */

    /* Optional output bounds. When both scalar bounds are 0 and arrays are NULL, output is unbounded. */
    temsys_real_t out_min;              /**< Scalar lower output limit [ctrl] */
    temsys_real_t out_max;              /**< Scalar upper output limit [ctrl] */

    temsys_real_t max_rate_per_s;       /**< Output slew-rate limit [ctrl/s]. Values <= 0 disable */
    temsys_real_t safe_output;          /**< Output emitted during safe state or input fault [ctrl] */

    /* Optional integral bounds. When both are 0, separate integral clamping is disabled. */
    temsys_real_t integral_min;         /**< Lower integral clamp [ctrl] */
    temsys_real_t integral_max;         /**< Upper integral clamp [ctrl] */

    /* Measurement range and stale-sample detection. Zero disables each check. */
    temsys_real_t meas_min;             /**< Lower valid measurement bound [meas] */
    temsys_real_t meas_max;             /**< Upper valid measurement bound [meas] */
    temsys_real_t stale_sample_epsilon; /**< Equality tolerance for stale-sample comparison, non-negative */
    uint32_t stale_sample_limit;        /**< Consecutive identical samples required to flag a fault */
    bool auto_safe_on_fault;            /**< Enter safe state on stale-sample or range faults */
} ctrl_pid_config_t;

/** @cond INTERNAL */
struct ctrl_pid_t {
    size_t dim;
    temsys_real_t *internal_buffer;
    temsys_real_t *integral_accum;
    temsys_real_t *prev_measurement;
    temsys_real_t *prev_output;
    temsys_real_t *kp;
    temsys_real_t *ki;
    temsys_real_t *kd;
    temsys_real_t *out_min;
    temsys_real_t *out_max;
    temsys_real_t *stale_count;
    temsys_real_t sample_period_s;
    temsys_real_t inv_sample_period;
    temsys_real_t max_rate_per_s;
    temsys_real_t safe_output;
    temsys_real_t integral_min;
    temsys_real_t integral_max;
    temsys_real_t meas_min;
    temsys_real_t meas_max;
    temsys_real_t stale_sample_epsilon;
    uint32_t stale_sample_limit;
    temsys_fault_flags_t fault_flags;
    ctrl_pid_mode_t mode;
    bool integral_clamped;
    bool meas_limits_enabled;
    bool auto_safe_on_fault;
    bool is_initialized;
    bool is_safe_state;
    bool has_prev_output;
    bool has_prev_measurement;
    bool owns_struct;
};
/** @endcond */

typedef struct ctrl_pid_t ctrl_pid_storage_t;
typedef struct ctrl_pid_t *ctrl_pid_handle_t;
#define CTRL_PID_STORAGE_BYTES sizeof(ctrl_pid_storage_t)

/**
 * @brief Initialize a PID instance.
 */
temsys_status_t ctrl_pid_init(ctrl_pid_storage_t *storage,
                           const ctrl_pid_config_t *config,
                           ctrl_pid_handle_t *ret_pid);

temsys_status_t ctrl_pid_deinit(ctrl_pid_handle_t pid);

#if TEMSYS_ENABLE_DYNAMIC_ALLOC
/**
 * @brief Allocate and initialize a PID instance on the heap.
 */
temsys_status_t ctrl_pid_create(const ctrl_pid_config_t *config, ctrl_pid_handle_t *ret_pid);
temsys_status_t ctrl_pid_destroy(ctrl_pid_handle_t pid);
#endif

/**
 * @brief Zero integral accumulators, history, and fault flags.
 */
temsys_status_t ctrl_pid_reset(ctrl_pid_handle_t pid);

temsys_status_t ctrl_pid_set_gains(ctrl_pid_handle_t pid, temsys_real_t kp, temsys_real_t ki, temsys_real_t kd);
temsys_status_t ctrl_pid_set_gains_channel(ctrl_pid_handle_t pid, size_t channel, temsys_real_t kp, temsys_real_t ki, temsys_real_t kd);
temsys_status_t ctrl_pid_set_limits(ctrl_pid_handle_t pid, temsys_real_t out_min, temsys_real_t out_max);
temsys_status_t ctrl_pid_set_limits_channel(ctrl_pid_handle_t pid, size_t channel, temsys_real_t out_min, temsys_real_t out_max);
temsys_status_t ctrl_pid_set_rate_limit(ctrl_pid_handle_t pid, temsys_real_t max_rate_per_s);
temsys_status_t ctrl_pid_set_safe_output(ctrl_pid_handle_t pid, temsys_real_t safe_output);
temsys_status_t ctrl_pid_set_integral_limits(ctrl_pid_handle_t pid, temsys_real_t integral_min, temsys_real_t integral_max);
temsys_status_t ctrl_pid_set_measurement_limits(ctrl_pid_handle_t pid, temsys_real_t meas_min, temsys_real_t meas_max);
temsys_status_t ctrl_pid_set_stale_detection(ctrl_pid_handle_t pid, uint32_t sample_limit, temsys_real_t epsilon);

/**
 * @brief Switch between automatic and manual operating modes.
 */
temsys_status_t ctrl_pid_set_mode(ctrl_pid_handle_t pid, ctrl_pid_mode_t mode);
temsys_status_t ctrl_pid_get_mode(ctrl_pid_handle_t pid, ctrl_pid_mode_t *out_mode);

/**
 * @brief Preload integral and output history for manual to automatic transfer.
 */
temsys_status_t ctrl_pid_track_output(ctrl_pid_handle_t pid,
                                      const temsys_real_t *manual_outputs,
                                      const temsys_real_t *setpoints,
                                      const temsys_real_t *measurements);

/**
 * @brief Latch safe state, zero integral terms, and emit safe_output until cleared.
 */
temsys_status_t ctrl_pid_enter_safe_state(ctrl_pid_handle_t pid);
temsys_status_t ctrl_pid_clear_safe_state(ctrl_pid_handle_t pid);
temsys_status_t ctrl_pid_clear_fault_flags(ctrl_pid_handle_t pid);

temsys_status_t ctrl_pid_get_fault_flags(ctrl_pid_handle_t pid, temsys_fault_flags_t *out_flags);
#if TEMSYS_ENABLE_DIAGNOSTICS
temsys_status_t ctrl_pid_get_last_output(ctrl_pid_handle_t pid, size_t channel, temsys_real_t *out_value);
temsys_status_t ctrl_pid_get_integral(ctrl_pid_handle_t pid, size_t channel, temsys_real_t *out_value);
temsys_status_t ctrl_pid_is_saturated(ctrl_pid_handle_t pid, size_t channel, bool *out_saturated);
#endif

/**
 * @brief Compute control outputs for one sample across all channels.
 *
 * Returns TEMSYS_ERR_NON_FINITE on non-finite input without mutating state.
 *
 * @param[in]  pid                  Controller handle.
 * @param[in]  setpoints            Target references, size dim.
 * @param[in]  measurements         Process measurements, size dim.
 * @param[in]  feedforwards         Optional feedforward terms, size dim, may be NULL.
 * @param[in]  observer_derivatives Optional external derivative terms, size dim, may be NULL.
 * @param[out] out_control_signals  Computed control outputs, size dim.
 */
temsys_status_t ctrl_pid_process(ctrl_pid_handle_t pid,
                              const temsys_real_t *setpoints,
                              const temsys_real_t *measurements,
                              const temsys_real_t *feedforwards,
                              const temsys_real_t *observer_derivatives,
                              temsys_real_t *out_control_signals);

/**
 * @brief Single-channel variant of ctrl_pid_process. Requires dim == 1.
 */
temsys_status_t ctrl_pid_process_scalar(ctrl_pid_handle_t pid,
                                     temsys_real_t setpoint,
                                     temsys_real_t measurement,
                                     temsys_real_t feedforward,
                                     const temsys_real_t *observer_derivative,
                                     temsys_real_t *out_control_signal);

#ifdef __cplusplus
}
#endif
