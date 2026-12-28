/**
 * @file ctrl_dtc.h
 * @brief Generic decoupled Dead-Time Compensator (Smith predictor + optional
 *        mismatch filter) compatible with ctrl_pid, ctrl_imc, or external controllers.
 *
 * Composition loop per sample k:
 *   1. ctrl_dtc_compensate(dtc, y_measured, &y_compensated);
 *   2. u_applied = controller(setpoint, y_compensated);
 *   3. ctrl_dtc_update_control(dtc, u_applied);
 */

#pragma once

#include "temsys_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define CTRL_DTC_BUFFER_SIZE(delay_steps) ((delay_steps) + 1u)
#define CTRL_DTC_STORAGE_BYTES            160u

typedef struct {
    union {
        void *align_ptr;
        temsys_real_t align_real;
        uint64_t align_u64;
    } _align;
    uint8_t bytes[CTRL_DTC_STORAGE_BYTES];
} ctrl_dtc_storage_t;

typedef enum {
    CTRL_DTC_MODEL_FIRST_ORDER = 0,  /**< Gp(s) = kp / (tau_p * s + 1) */
    CTRL_DTC_MODEL_SECOND_ORDER = 1  /**< Gp(s) = kp * wn^2 / (s^2 + 2*zeta*wn*s + wn^2) */
} ctrl_dtc_model_t;

typedef struct {
    ctrl_dtc_model_t model;                /**< Internal delay-free plant model */
    temsys_real_t sample_period_s;         /**< Sampling period [s] (> 0) */
    temsys_real_t plant_gain;              /**< Static plant gain kp */
    temsys_real_t plant_time_constant_s;   /**< tau_p [s] (> 0, for FIRST_ORDER) */
    temsys_real_t plant_natural_freq_rad_s;/**< wn [rad/s] (> 0, for SECOND_ORDER) */
    temsys_real_t plant_damping_ratio;     /**< zeta (>= 0, for SECOND_ORDER) */
    size_t delay_steps;                    /**< Transport delay in discrete samples (>= 0) */
    temsys_real_t mismatch_filter_tau_s;   /**< Optional LPF tau [s] on (y - y_m_delayed); 0 = classical Smith */
    temsys_real_t *delay_buffer;           /**< Caller buffer of CTRL_DTC_BUFFER_SIZE(delay_steps) */
} ctrl_dtc_config_t;

typedef struct ctrl_dtc_t *ctrl_dtc_handle_t;

temsys_status_t ctrl_dtc_init(ctrl_dtc_storage_t *storage,
                              const ctrl_dtc_config_t *config,
                              ctrl_dtc_handle_t *ret_dtc);
temsys_status_t ctrl_dtc_deinit(ctrl_dtc_handle_t dtc);
temsys_status_t ctrl_dtc_reset(ctrl_dtc_handle_t dtc);
temsys_status_t ctrl_dtc_get_fault_flags(ctrl_dtc_handle_t dtc, temsys_fault_flags_t *out_flags);
temsys_status_t ctrl_dtc_clear_fault_flags(ctrl_dtc_handle_t dtc);

/**
 * @brief Compute delay-compensated feedback y_comp = y_model_now + filter(y_meas - y_model_delayed).
 */
temsys_status_t ctrl_dtc_compensate(ctrl_dtc_handle_t dtc,
                                    temsys_real_t measured_y,
                                    temsys_real_t *out_compensated_y);

/**
 * @brief Advance internal delay-free plant model and circular delay line with actual applied control u.
 */
temsys_status_t ctrl_dtc_update_control(ctrl_dtc_handle_t dtc, temsys_real_t applied_u);

/**
 * @brief Read current undelayed internal model prediction.
 */
temsys_status_t ctrl_dtc_get_model_output(ctrl_dtc_handle_t dtc, temsys_real_t *out_model_y);

#ifdef __cplusplus
}
#endif
