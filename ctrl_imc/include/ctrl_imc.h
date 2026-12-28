/**
 * @file ctrl_imc.h
 * @brief N-dimensional first-order Internal Model Control (IMC) controller.
 *
 * Regulates first-order physical plants (such as thermal chambers, DC motor
 * velocity loops, or fluid levels) using plant parameters rather than manual
 * PID gain tuning.
 *
 * Continuous model and tuning filter:
 *   Plant:  Gp(s) = kp / (tau_p * s + 1)
 *   Filter: F(s)  = 1 / (tau_c * s + 1)
 *
 * Tustin-discretized control law per channel (dt = sample_period_s):
 *   e[k] = r[k] - y[k]
 *   u[k] = u[k-1] + k1 * e[k] + k2 * e[k-1]
 *   k1   = dt / (2 * tau_c * kp) + tau_p / (tau_c * kp)
 *   k2   = dt / (2 * tau_c * kp) - tau_p / (tau_c * kp)
 *
 * Units:
 *   - r, y: measurement unit [y]
 *   - u, out_min, out_max, safe_output: actuator unit [u]
 *   - kp (plant_gain): [y/u] (!= 0), tau_p, tau_c, dt: [s] (> 0)
 */

#pragma once

#include "temsys_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Number of temsys_real_t elements required in config->memory_buffer. */
#define CTRL_IMC_BUFFER_SIZE(dim) ((dim) * 17u)
#define CTRL_IMC_STORAGE_BYTES    256u

/* Minimal quick-start initializer; leaves output saturation and rate limiting disabled. */
#define CTRL_IMC_CONFIG_DEFAULT(dim_val, dt_s, kp_val, tau_p_s, tau_c_s, buf_ptr) \
    {                                                                             \
        .dim = (dim_val),                                                         \
        .sample_period_s = (dt_s),                                                \
        .plant_gain = (kp_val),                                                   \
        .plant_time_constant_s = (tau_p_s),                                       \
        .control_time_constant_s = (tau_c_s),                                     \
        .memory_buffer = (buf_ptr)                                                \
    }

/* Backward-compatibility aliases for v0.1 callers. */
typedef temsys_status_t ctrl_imc_status_t;
#define CTRL_IMC_OK                TEMSYS_OK
#define CTRL_IMC_ERR_INVALID_ARG   TEMSYS_ERR_INVALID_ARG
#define CTRL_IMC_ERR_INVALID_STATE TEMSYS_ERR_INVALID_STATE
#define CTRL_IMC_ERR_NO_MEM        TEMSYS_ERR_NO_MEM

/* Operating mode for bumpless manual/automatic transitions. */
typedef enum {
    CTRL_IMC_MODE_AUTO = 0,
    CTRL_IMC_MODE_MANUAL = 1
} ctrl_imc_mode_t;

/* Internal plant model order (delay-free rational core; compose with ctrl_dtc for dead-time). */
typedef enum {
    CTRL_IMC_ORDER_FIRST = 0,  /**< First-order: Gp(s) = kp / (tau_p * s + 1) */
    CTRL_IMC_ORDER_SECOND = 1  /**< Second-order: Gp(s) = kp / (a2*s^2 + a1*s + 1) */
} ctrl_imc_order_t;

/* Caller-owned opaque storage for static instantiation. */
typedef struct {
    union {
        void *align_ptr;
        temsys_real_t align_real;
        uint64_t align_u64;
    } _align;
    uint8_t bytes[CTRL_IMC_STORAGE_BYTES];
} ctrl_imc_storage_t;

typedef struct {
    size_t dim;                                       /**< Channel count (> 0) */
    ctrl_imc_order_t order;                           /**< Model order: FIRST (default) or SECOND */
    temsys_real_t sample_period_s;                    /**< Sampling period in seconds (> 0) */

    /* Per-channel plant parameters (optional; NULL uses scalar values) */
    const temsys_real_t *plant_gain_array;               /**< Plant static gains [y/u] (size dim, may be NULL) */
    const temsys_real_t *plant_time_constant_s_array;    /**< Plant time constants [s] (size dim, may be NULL) */
    const temsys_real_t *control_time_constant_s_array;  /**< Closed-loop time constants [s] (size dim, may be NULL) */
    temsys_real_t plant_gain;                            /**< Scalar plant static gain [y/u] (!= 0) */
    temsys_real_t plant_time_constant_s;                 /**< Scalar plant time constant [s] (> 0 for FIRST or real-pole SECOND) */
    temsys_real_t plant_time_constant2_s;                /**< Second real time constant [s] (> 0 for SECOND if wn == 0) */
    temsys_real_t plant_natural_freq_rad_s;              /**< Natural frequency wn [rad/s] (> 0 for general SECOND) */
    temsys_real_t plant_damping_ratio;                   /**< Damping ratio zeta (>= 0, paired with wn > 0) */
    temsys_real_t control_time_constant_s;               /**< Scalar closed-loop time constant [s] (> 0) */

    /* Output limits (optional; NULL uses scalar values).
     * When both out_min and out_max are 0, saturation is disabled [-TEMSYS_REAL_MAX, +TEMSYS_REAL_MAX]. */
    const temsys_real_t *out_min_array;                  /**< Lower limits (size dim, may be NULL) */
    const temsys_real_t *out_max_array;                  /**< Upper limits (size dim, may be NULL) */
    temsys_real_t out_min;                               /**< Scalar lower limit */
    temsys_real_t out_max;                               /**< Scalar upper limit (> out_min, or both 0 for unbounded) */

    temsys_real_t max_rate_per_s;                        /**< Slew-rate limit [units/s]; <= 0 disables */
    temsys_real_t safe_output;                           /**< Output emitted in safe state or on non-finite input */

    /* Measurement plausibility and frozen-sensor detection (0 disables each check). */
    temsys_real_t meas_min;                              /**< Lower valid measurement bound [y] */
    temsys_real_t meas_max;                              /**< Upper valid measurement bound [y] (> meas_min, or both 0) */
    uint32_t stale_sample_limit;                         /**< Consecutive identical samples before fault; 0 disables */
    temsys_real_t stale_sample_epsilon;                  /**< Tolerance for identical sample comparison (>= 0) */
    bool auto_safe_on_fault;                             /**< Latch safe state automatically on stale/range faults */

    /* Caller-allocated array of CTRL_IMC_BUFFER_SIZE(dim) elements.
     * Required for ctrl_imc_init(); may be NULL in ctrl_imc_create(). */
    temsys_real_t *memory_buffer;
} ctrl_imc_config_t;

typedef struct ctrl_imc_t *ctrl_imc_handle_t;

/**
 * @brief Initialize an IMC instance using caller-owned storage.
 */
temsys_status_t ctrl_imc_init(ctrl_imc_storage_t *storage,
                           const ctrl_imc_config_t *config,
                           ctrl_imc_handle_t *ret_imc);

temsys_status_t ctrl_imc_deinit(ctrl_imc_handle_t imc);

#if TEMSYS_ENABLE_DYNAMIC_ALLOC
/**
 * @brief Allocate and initialize an IMC instance on the heap.
 */
temsys_status_t ctrl_imc_create(const ctrl_imc_config_t *config, ctrl_imc_handle_t *ret_imc);
temsys_status_t ctrl_imc_destroy(ctrl_imc_handle_t imc);
#endif

/**
 * @brief Zero historical states and fault flags.
 */
temsys_status_t ctrl_imc_reset(ctrl_imc_handle_t imc);

temsys_status_t ctrl_imc_set_limits(ctrl_imc_handle_t imc, temsys_real_t out_min, temsys_real_t out_max);
temsys_status_t ctrl_imc_set_limits_channel(ctrl_imc_handle_t imc, size_t channel, temsys_real_t out_min, temsys_real_t out_max);
temsys_status_t ctrl_imc_set_control_time_constant(ctrl_imc_handle_t imc, temsys_real_t tau_c);
temsys_status_t ctrl_imc_set_control_time_constant_channel(ctrl_imc_handle_t imc, size_t channel, temsys_real_t tau_c);
temsys_status_t ctrl_imc_set_rate_limit(ctrl_imc_handle_t imc, temsys_real_t max_rate_per_s);
temsys_status_t ctrl_imc_set_safe_output(ctrl_imc_handle_t imc, temsys_real_t safe_output);
temsys_status_t ctrl_imc_set_measurement_limits(ctrl_imc_handle_t imc, temsys_real_t meas_min, temsys_real_t meas_max);
temsys_status_t ctrl_imc_set_stale_detection(ctrl_imc_handle_t imc, uint32_t sample_limit, temsys_real_t epsilon);

/**
 * @brief Switch between automatic and manual modes for bumpless transfer.
 */
temsys_status_t ctrl_imc_set_mode(ctrl_imc_handle_t imc, ctrl_imc_mode_t mode);
temsys_status_t ctrl_imc_get_mode(ctrl_imc_handle_t imc, ctrl_imc_mode_t *out_mode);

/**
 * @brief Preload output and error history so switching MANUAL -> AUTO is bumpless.
 */
temsys_status_t ctrl_imc_track_output(ctrl_imc_handle_t imc,
                                      const temsys_real_t *manual_outputs,
                                      const temsys_real_t *references,
                                      const temsys_real_t *measurements);

/**
 * @brief Latch safe state, zero history, and emit safe_output until cleared.
 */
temsys_status_t ctrl_imc_enter_safe_state(ctrl_imc_handle_t imc);
temsys_status_t ctrl_imc_clear_safe_state(ctrl_imc_handle_t imc);
temsys_status_t ctrl_imc_clear_fault_flags(ctrl_imc_handle_t imc);

temsys_status_t ctrl_imc_get_fault_flags(ctrl_imc_handle_t imc, temsys_fault_flags_t *out_flags);
temsys_status_t ctrl_imc_get_last_output(ctrl_imc_handle_t imc, size_t channel, temsys_real_t *out_value);
temsys_status_t ctrl_imc_get_last_error(ctrl_imc_handle_t imc, size_t channel, temsys_real_t *out_value);
temsys_status_t ctrl_imc_get_gains(ctrl_imc_handle_t imc, size_t channel, temsys_real_t *out_k1, temsys_real_t *out_k2);
temsys_status_t ctrl_imc_is_saturated(ctrl_imc_handle_t imc, size_t channel, bool *out_saturated);

/**
 * @brief Compute N-dimensional IMC control outputs for one sample.
 *
 * @param[in]  imc                 Controller handle.
 * @param[in]  references          Target setpoints (size dim).
 * @param[in]  measurements        Current process measurements (size dim).
 * @param[out] out_control_signals Computed control outputs (size dim).
 */
temsys_status_t ctrl_imc_process(ctrl_imc_handle_t imc,
                              const temsys_real_t *references,
                              const temsys_real_t *measurements,
                              temsys_real_t *out_control_signals);

/**
 * @brief Single-channel variant of ctrl_imc_process() (requires dim == 1).
 */
temsys_status_t ctrl_imc_process_scalar(ctrl_imc_handle_t imc,
                                     temsys_real_t reference,
                                     temsys_real_t measurement,
                                     temsys_real_t *out_control_signal);

#ifdef __cplusplus
}
#endif
