/**
 * @file ctrl_dtc.h
 * @brief Dead-time compensator with Smith predictor and optional mismatch filter.
 *
 * Step sequence per sample k:
 *   1. ctrl_dtc_compensate(dtc, y_measured, &y_compensated)
 *   2. u_applied = controller(setpoint, y_compensated)
 *   3. ctrl_dtc_update_control(dtc, u_applied)
 */

#pragma once

#include "temsys_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Number of temsys_real_t elements required in delay_buffer. */
#define CTRL_DTC_BUFFER_SIZE(delay_steps) ((delay_steps) + 1u)
typedef enum {
    CTRL_DTC_MODEL_FIRST_ORDER = 0,  /**< First-order model Gp(s) = kp / (tau_p * s + 1) */
    CTRL_DTC_MODEL_SECOND_ORDER = 1  /**< Second-order model Gp(s) = kp * wn^2 / (s^2 + 2*zeta*wn*s + wn^2) */
} ctrl_dtc_model_t;

typedef struct {
    ctrl_dtc_model_t model;                 /**< Internal delay-free plant model */
    temsys_real_t sample_period_s;          /**< Sampling period [s], greater than 0 */
    temsys_real_t plant_gain;               /**< Static plant gain [meas/ctrl] */
    temsys_real_t plant_time_constant_s;    /**< Time constant tau_p [s] for first-order mode */
    temsys_real_t plant_natural_freq_rad_s; /**< Natural frequency wn [rad/s] for second-order mode */
    temsys_real_t plant_damping_ratio;      /**< Damping ratio zeta for second-order mode, non-negative */
    size_t delay_steps;                     /**< Transport delay in discrete samples */
    temsys_real_t mismatch_filter_tau_s;    /**< Optional LPF time constant [s] on mismatch error. Zero disables */
    temsys_real_t *delay_buffer;            /**< Caller buffer of CTRL_DTC_BUFFER_SIZE(delay_steps) elements */
} ctrl_dtc_config_t;

/** @cond INTERNAL */
struct ctrl_dtc_t {
    size_t delay_steps;
    size_t buf_len;
    size_t head;
    temsys_real_t *delay_buf;
    temsys_real_t *internal_buffer;
    temsys_real_t dt;
    temsys_real_t kp;
    temsys_real_t fo_a;
    temsys_real_t fo_b;
    temsys_real_t wn_sq;
    temsys_real_t two_zeta_wn;
    temsys_real_t mismatch_alpha;
    temsys_real_t ym;
    temsys_real_t dym;
    temsys_real_t mismatch_filt;
    ctrl_dtc_model_t model;
    temsys_fault_flags_t fault_flags;
    bool is_initialized;
    bool owns_struct;
};
/** @endcond */

typedef struct ctrl_dtc_t ctrl_dtc_storage_t;
typedef struct ctrl_dtc_t *ctrl_dtc_handle_t;
#define CTRL_DTC_STORAGE_BYTES sizeof(ctrl_dtc_storage_t)

temsys_status_t ctrl_dtc_init(ctrl_dtc_storage_t *storage,
                              const ctrl_dtc_config_t *config,
                              ctrl_dtc_handle_t *ret_dtc);
temsys_status_t ctrl_dtc_deinit(ctrl_dtc_handle_t dtc);

#if TEMSYS_ENABLE_DYNAMIC_ALLOC
temsys_status_t ctrl_dtc_create(const ctrl_dtc_config_t *config, ctrl_dtc_handle_t *ret_dtc);
temsys_status_t ctrl_dtc_destroy(ctrl_dtc_handle_t dtc);
#endif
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
