/**
 * @file ctrl_autotune.h
 * @brief Non-blocking relay and FOPDT step-response autotuner.
 *
 * Identifies plant dynamics or ultimate oscillation parameters online without
 * blocking loops or heap allocation, emitting tuning parameters for ctrl_pid,
 * ctrl_imc, and ctrl_dtc.
 */

#pragma once

#include "temsys_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define CTRL_AUTOTUNE_STORAGE_BYTES 1024u

typedef struct {
    union {
        void *align_ptr;
        temsys_real_t align_real;
        uint64_t align_u64;
    } _align;
    uint8_t bytes[CTRL_AUTOTUNE_STORAGE_BYTES];
} ctrl_autotune_storage_t;

typedef enum {
    CTRL_AUTOTUNE_METHOD_RELAY = 0,     /**< Closed-loop relay feedback (Astrom-Hagglund) */
    CTRL_AUTOTUNE_METHOD_STEP_FOPDT     /**< Open-loop step response identifying FOPDT (K, tau, theta) */
} ctrl_autotune_method_t;

typedef enum {
    CTRL_AUTOTUNE_RULE_IMC_LAMBDA = 0,  /**< Conservative IMC/Lambda tuning */
    CTRL_AUTOTUNE_RULE_TYREUS_LUYBEN,   /**< Damped Tyreus-Luyben tuning */
    CTRL_AUTOTUNE_RULE_ZN_PI,           /**< Ziegler-Nichols PI tuning */
    CTRL_AUTOTUNE_RULE_ZN_PID           /**< Ziegler-Nichols PID tuning */
} ctrl_autotune_rule_t;

typedef enum {
    CTRL_AUTOTUNE_STATE_IDLE = 0,       /**< Ready; call ctrl_autotune_start() to begin */
    CTRL_AUTOTUNE_STATE_RUNNING,        /**< Excitation and identification active */
    CTRL_AUTOTUNE_STATE_DONE,           /**< Identification completed; result is valid */
    CTRL_AUTOTUNE_STATE_ABORTED,        /**< Stopped by caller or runtime safety fault */
    CTRL_AUTOTUNE_STATE_TIMEOUT         /**< Exceeded timeout_s without converging */
} ctrl_autotune_state_t;

typedef struct {
    ctrl_autotune_method_t method;      /**< Identification method */
    ctrl_autotune_rule_t rule;          /**< Controller tuning rule */
    temsys_real_t sample_period_s;      /**< Sampling period [s], greater than 0 */
    temsys_real_t setpoint;             /**< Switching target [meas] for RELAY mode */
    temsys_real_t bias_output;          /**< Baseline actuator command [ctrl] */
    temsys_real_t output_step;          /**< Excitation amplitude [ctrl], greater than 0 */
    temsys_real_t hysteresis;           /**< Full hysteresis band width [meas], non-negative */
    temsys_real_t filter_tau_s;         /**< Optional measurement LPF time constant [s], non-negative */
    temsys_real_t safe_output;          /**< Output emitted on abort, timeout, or fault [ctrl] */
    temsys_real_t out_min;              /**< Optional lower actuator limit [ctrl]. Both bounds 0 disable */
    temsys_real_t out_max;              /**< Optional upper actuator limit [ctrl] */
    temsys_real_t meas_min;             /**< Optional lower measurement bound [meas]. Both bounds 0 disable */
    temsys_real_t meas_max;             /**< Optional upper measurement bound [meas] */
    temsys_real_t timeout_s;            /**< Maximum commissioning duration [s], greater than 0 */
    temsys_real_t closed_loop_tau_s;    /**< Desired closed-loop time constant [s]. Zero auto-selects */
    temsys_real_t settle_band_ratio;    /**< Steady-state band ratio [dimensionless] for STEP_FOPDT. Zero selects 0.01 */
    temsys_real_t settle_hold_s;        /**< Required steady hold time [s] for STEP_FOPDT. Zero selects 10 * dt */
    size_t min_cycles;                  /**< Valid relay cycles after transient [cycles]. Zero selects 4 */
} ctrl_autotune_config_t;

typedef struct {
    bool valid;
    temsys_real_t ultimate_gain_ku;        /**< Ultimate gain [ctrl/meas] in RELAY mode */
    temsys_real_t ultimate_period_tu_s;    /**< Ultimate oscillation period [s] in RELAY mode */
    temsys_real_t asymmetry_ratio;         /**< Ratio of high to low half-period [dimensionless] in RELAY mode */
    temsys_real_t plant_gain;              /**< Static plant gain [meas/ctrl] in STEP_FOPDT mode */
    temsys_real_t plant_time_constant_s;   /**< Plant time constant [s] in STEP_FOPDT mode */
    temsys_real_t dead_time_s;             /**< Transport dead time [s] in STEP_FOPDT mode */
    size_t delay_steps;                    /**< Rounded dead time [samples] in STEP_FOPDT mode */
    temsys_real_t kp;                      /**< Recommended proportional gain [ctrl/meas] */
    temsys_real_t ki;                      /**< Recommended integral gain [ctrl/(meas·s)] */
    temsys_real_t kd;                      /**< Recommended derivative gain [ctrl·s/meas] */
    temsys_real_t control_time_constant_s; /**< Recommended closed-loop time constant [s] for ctrl_imc */
} ctrl_autotune_result_t;

typedef struct ctrl_autotune_t *ctrl_autotune_handle_t;

temsys_status_t ctrl_autotune_init(ctrl_autotune_storage_t *storage,
                                   const ctrl_autotune_config_t *config,
                                   ctrl_autotune_handle_t *ret_tuner);
temsys_status_t ctrl_autotune_deinit(ctrl_autotune_handle_t tuner);

#if TEMSYS_ENABLE_DYNAMIC_ALLOC
temsys_status_t ctrl_autotune_create(const ctrl_autotune_config_t *config,
                                     ctrl_autotune_handle_t *ret_tuner);
temsys_status_t ctrl_autotune_destroy(ctrl_autotune_handle_t tuner);
#endif

temsys_status_t ctrl_autotune_reset(ctrl_autotune_handle_t tuner);
temsys_status_t ctrl_autotune_start(ctrl_autotune_handle_t tuner);
temsys_status_t ctrl_autotune_abort(ctrl_autotune_handle_t tuner);

/**
 * @brief Advance the autotuner by one sampling period.
 *
 * Writes the actuator command to out_control_signal and optionally reports the
 * updated state in out_state (may be NULL). Returns TEMSYS_ERR_NON_FINITE or
 * TEMSYS_ERR_FAULT_ACTIVE on safety or timeout trips while emitting safe_output.
 */
temsys_status_t ctrl_autotune_step(ctrl_autotune_handle_t tuner,
                                   temsys_real_t measurement,
                                   temsys_real_t *out_control_signal,
                                   ctrl_autotune_state_t *out_state);

temsys_status_t ctrl_autotune_get_state(ctrl_autotune_handle_t tuner,
                                        ctrl_autotune_state_t *out_state);
temsys_status_t ctrl_autotune_get_result(ctrl_autotune_handle_t tuner,
                                         ctrl_autotune_result_t *out_result);
temsys_status_t ctrl_autotune_get_fault_flags(ctrl_autotune_handle_t tuner,
                                              temsys_fault_flags_t *out_flags);
temsys_status_t ctrl_autotune_clear_fault_flags(ctrl_autotune_handle_t tuner);

#ifdef __cplusplus
}
#endif
