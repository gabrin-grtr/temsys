/**
 * @file ctrl_imc.h
 * @brief Internal Model Control controller.
 *
 * Supports first-order and second-order delay-free plant models discretized
 * with Tustin. For dead-time compensation, pair this controller with ctrl_dtc.
 *
 * First-order model:
 *   Gp(s) = kp / (tau_p * s + 1)
 *   F(s)  = 1 / (tau_c * s + 1)
 *   u[k]  = u[k-1] + k1 * e[k] + k2 * e[k-1]
 *   k1    = dt / (2 * tau_c * kp) + tau_p / (tau_c * kp)
 *   k2    = dt / (2 * tau_c * kp) - tau_p / (tau_c * kp)
 *
 * Second-order model:
 *   Gp(s) = kp / (a2 * s^2 + a1 * s + 1)
 *   F(s)  = 1 / (tau_c * s + 1)^2
 *   du[k] = k_du * du[k-1] + k1 * e[k] + k2 * e[k-1] + k3 * e[k-2]
 *   u[k]  = u[k-1] + du[k]
 */

#pragma once

#include "temsys_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Number of temsys_real_t elements required in config->memory_buffer. */
#define CTRL_IMC_BUFFER_SIZE(dim) ((dim) * 17u)
/* Default initializer. Saturation and rate limiting start disabled. */
#define CTRL_IMC_CONFIG_DEFAULT(dim_val, dt_s, kp_val, tau_p_s, tau_c_s, buf_ptr) \
    {                                                                             \
        .dim = (dim_val),                                                         \
        .sample_period_s = (dt_s),                                                \
        .plant_gain = (kp_val),                                                   \
        .plant_time_constant_s = (tau_p_s),                                       \
        .control_time_constant_s = (tau_c_s),                                     \
        .memory_buffer = (buf_ptr)                                                \
    }

/* Operating mode for manual and automatic transfers. */
typedef enum {
    CTRL_IMC_MODE_AUTO = 0,
    CTRL_IMC_MODE_MANUAL = 1
} ctrl_imc_mode_t;

/* Rational plant model order without transport delay. */
typedef enum {
    CTRL_IMC_ORDER_FIRST = 0,  /**< First-order plant model */
    CTRL_IMC_ORDER_SECOND = 1  /**< Second-order plant model */
} ctrl_imc_order_t;

/* Opaque caller-allocated instance storage. */
typedef struct {
    size_t dim;                                          /**< Channel count, greater than 0 */

    /* Optional per-channel arrays. When NULL, the scalar value applies to all channels. */
    const temsys_real_t *plant_gain_array;               /**< Plant static gains [meas/ctrl], size dim, may be NULL */
    const temsys_real_t *plant_time_constant_s_array;    /**< Plant time constants [s], size dim, may be NULL */
    const temsys_real_t *control_time_constant_s_array;  /**< Closed-loop time constants [s], size dim, may be NULL */
    const temsys_real_t *out_min_array;                  /**< Lower output limits [ctrl], size dim, may be NULL */
    const temsys_real_t *out_max_array;                  /**< Upper output limits [ctrl], size dim, may be NULL */

    /* Caller buffer of CTRL_IMC_BUFFER_SIZE(dim) temsys_real_t elements.
     * Required for ctrl_imc_init. Optional in ctrl_imc_create. */
    temsys_real_t *memory_buffer;

    temsys_real_t sample_period_s;                       /**< Sampling period [s], greater than 0 */
    temsys_real_t plant_gain;                            /**< Scalar plant static gain [meas/ctrl], non-zero */
    temsys_real_t plant_time_constant_s;                 /**< First time constant [s], greater than 0 */
    temsys_real_t plant_time_constant2_s;                /**< Second real time constant [s] when natural frequency is 0 */
    temsys_real_t plant_natural_freq_rad_s;              /**< Natural frequency [rad/s] for second-order mode */
    temsys_real_t plant_damping_ratio;                   /**< Damping ratio [dimensionless], non-negative, used when natural frequency exceeds 0 */
    temsys_real_t control_time_constant_s;               /**< Closed-loop time constant [s], greater than 0 */

    /* Optional output bounds. When both scalar bounds are 0 and arrays are NULL, output is unbounded. */
    temsys_real_t out_min;                               /**< Scalar lower output limit [ctrl] */
    temsys_real_t out_max;                               /**< Scalar upper output limit [ctrl] */

    temsys_real_t max_rate_per_s;                        /**< Output slew-rate limit [ctrl/s]. Values <= 0 disable */
    temsys_real_t safe_output;                           /**< Output emitted during safe state or input fault [ctrl] */

    /* Measurement range and stale-sample detection. Zero disables each check. */
    temsys_real_t meas_min;                              /**< Lower valid measurement bound [meas] */
    temsys_real_t meas_max;                              /**< Upper valid measurement bound [meas] */
    temsys_real_t stale_sample_epsilon;                  /**< Equality tolerance for stale-sample comparison, non-negative */
    ctrl_imc_order_t order;                              /**< Plant model order */
    uint32_t stale_sample_limit;                         /**< Consecutive identical samples required to flag a fault */
    bool auto_safe_on_fault;                             /**< Enter safe state on stale-sample or range faults */
} ctrl_imc_config_t;

/** @cond INTERNAL */
struct ctrl_imc_t {
    size_t dim;
    temsys_real_t *internal_buffer;
    temsys_real_t *prev_output;
    temsys_real_t *prev_error;
    temsys_real_t *prev_error2;
    temsys_real_t *prev_du;
    temsys_real_t *prev_measurement;
    temsys_real_t *k1;
    temsys_real_t *k2;
    temsys_real_t *k3;
    temsys_real_t *k_du;
    temsys_real_t *plant_gain;
    temsys_real_t *plant_time_constant_s;
    temsys_real_t *plant_a1;
    temsys_real_t *plant_a2;
    temsys_real_t *control_time_constant_s;
    temsys_real_t *stale_count;
    temsys_real_t *out_min;
    temsys_real_t *out_max;
    temsys_real_t sample_period_s;
    temsys_real_t max_rate_per_s;
    temsys_real_t safe_output;
    temsys_real_t meas_min;
    temsys_real_t meas_max;
    temsys_real_t stale_sample_epsilon;
    ctrl_imc_order_t order;
    uint32_t stale_sample_limit;
    temsys_fault_flags_t fault_flags;
    ctrl_imc_mode_t mode;
    bool meas_limits_enabled;
    bool auto_safe_on_fault;
    bool is_initialized;
    bool is_safe_state;
    bool has_prev_output;
    bool has_prev_measurement;
    bool owns_struct;
};
/** @endcond */

typedef struct ctrl_imc_t ctrl_imc_storage_t;
typedef struct ctrl_imc_t *ctrl_imc_handle_t;
#define CTRL_IMC_STORAGE_BYTES sizeof(ctrl_imc_storage_t)

/**
 * @brief Initialize an IMC instance.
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
 * @brief Switch between automatic and manual operating modes.
 */
temsys_status_t ctrl_imc_set_mode(ctrl_imc_handle_t imc, ctrl_imc_mode_t mode);
temsys_status_t ctrl_imc_get_mode(ctrl_imc_handle_t imc, ctrl_imc_mode_t *out_mode);

/**
 * @brief Preload output and error history for manual to automatic transfer.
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
#if TEMSYS_ENABLE_DIAGNOSTICS
temsys_status_t ctrl_imc_get_last_output(ctrl_imc_handle_t imc, size_t channel, temsys_real_t *out_value);
temsys_status_t ctrl_imc_get_last_error(ctrl_imc_handle_t imc, size_t channel, temsys_real_t *out_value);
temsys_status_t ctrl_imc_get_gains(ctrl_imc_handle_t imc, size_t channel, temsys_real_t *out_k1, temsys_real_t *out_k2);
temsys_status_t ctrl_imc_is_saturated(ctrl_imc_handle_t imc, size_t channel, bool *out_saturated);
#endif

/**
 * @brief Compute control outputs for one sample across all channels.
 *
 * Returns TEMSYS_ERR_NON_FINITE on non-finite input without mutating state.
 *
 * @param[in]  imc                 Controller handle.
 * @param[in]  references          Target setpoints, size dim.
 * @param[in]  measurements        Process measurements, size dim.
 * @param[out] out_control_signals Computed control outputs, size dim.
 */
temsys_status_t ctrl_imc_process(ctrl_imc_handle_t imc,
                              const temsys_real_t *references,
                              const temsys_real_t *measurements,
                              temsys_real_t *out_control_signals);

/**
 * @brief Single-channel variant of ctrl_imc_process. Requires dim == 1.
 */
temsys_status_t ctrl_imc_process_scalar(ctrl_imc_handle_t imc,
                                     temsys_real_t reference,
                                     temsys_real_t measurement,
                                     temsys_real_t *out_control_signal);

#ifdef __cplusplus
}
#endif
