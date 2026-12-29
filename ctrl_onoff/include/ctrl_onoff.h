/**
 * @file ctrl_onoff.h
 * @brief Hysteresis controller with minimum dwell times.
 */

#pragma once

#include "temsys_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Number of temsys_real_t elements required in memory_buffer. */
#define CTRL_ONOFF_BUFFER_SIZE(dim) ((dim) * 2u)
typedef struct {
    size_t dim;                    /**< Channel count, greater than 0 */
    temsys_real_t sample_period_s; /**< Sampling period [s], greater than 0 */
    temsys_real_t hysteresis;      /**< Full hysteresis band width [meas], non-negative */
    temsys_real_t on_output;       /**< Output when active [ctrl] */
    temsys_real_t off_output;      /**< Output when inactive [ctrl] */
    temsys_real_t safe_output;     /**< Output during safe state or input fault [ctrl] */
    temsys_real_t min_on_time_s;   /**< Minimum active dwell time [s], non-negative */
    temsys_real_t min_off_time_s;  /**< Minimum inactive dwell time [s], non-negative */
    temsys_real_t meas_min;        /**< Optional lower measurement bound [meas]. Both bounds 0 disable */
    temsys_real_t meas_max;        /**< Optional upper measurement bound [meas] */
    bool invert;                   /**< False activates below setpoint, true activates above setpoint */
    temsys_real_t *memory_buffer;  /**< Caller buffer of CTRL_ONOFF_BUFFER_SIZE(dim) elements */
} ctrl_onoff_config_t;

/** @cond INTERNAL */
struct ctrl_onoff_t {
    size_t dim;
    temsys_real_t *is_on;      /* 0.0 or 1.0 per channel */
    temsys_real_t *dwell_time; /* Elapsed time in current state [s] */
    temsys_real_t *internal_buffer;
    temsys_real_t dt;
    temsys_real_t half_hyst;
    temsys_real_t on_output;
    temsys_real_t off_output;
    temsys_real_t safe_output;
    temsys_real_t min_on_time_s;
    temsys_real_t min_off_time_s;
    temsys_real_t meas_min;
    temsys_real_t meas_max;
    temsys_fault_flags_t fault_flags;
    bool invert;
    bool meas_limits_enabled;
    bool is_safe_state;
    bool is_initialized;
    bool owns_struct;
};
/** @endcond */

typedef struct ctrl_onoff_t ctrl_onoff_storage_t;
typedef struct ctrl_onoff_t *ctrl_onoff_handle_t;
#define CTRL_ONOFF_STORAGE_BYTES sizeof(ctrl_onoff_storage_t)

temsys_status_t ctrl_onoff_init(ctrl_onoff_storage_t *storage,
                                const ctrl_onoff_config_t *config,
                                ctrl_onoff_handle_t *ret_ctrl);
temsys_status_t ctrl_onoff_deinit(ctrl_onoff_handle_t ctrl);

#if TEMSYS_ENABLE_DYNAMIC_ALLOC
temsys_status_t ctrl_onoff_create(const ctrl_onoff_config_t *config, ctrl_onoff_handle_t *ret_ctrl);
temsys_status_t ctrl_onoff_destroy(ctrl_onoff_handle_t ctrl);
#endif
temsys_status_t ctrl_onoff_reset(ctrl_onoff_handle_t ctrl);
temsys_status_t ctrl_onoff_enter_safe_state(ctrl_onoff_handle_t ctrl);
temsys_status_t ctrl_onoff_clear_safe_state(ctrl_onoff_handle_t ctrl);
temsys_status_t ctrl_onoff_get_fault_flags(ctrl_onoff_handle_t ctrl, temsys_fault_flags_t *out_flags);
temsys_status_t ctrl_onoff_clear_fault_flags(ctrl_onoff_handle_t ctrl);

temsys_status_t ctrl_onoff_process(ctrl_onoff_handle_t ctrl,
                                   const temsys_real_t *setpoints,
                                   const temsys_real_t *measurements,
                                   temsys_real_t *out_control_signals);
temsys_status_t ctrl_onoff_process_scalar(ctrl_onoff_handle_t ctrl,
                                          temsys_real_t setpoint,
                                          temsys_real_t measurement,
                                          temsys_real_t *out_control_signal);

#ifdef __cplusplus
}
#endif
