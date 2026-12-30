/**
 * @file ctrl_ramp.h
 * @brief Setpoint ramp limiter and trapezoidal profile generator.
 */

#pragma once

#include "temsys_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Number of temsys_real_t elements required in memory_buffer. */
#define CTRL_RAMP_BUFFER_SIZE(dim) ((dim) * 2u)
typedef struct {
    size_t dim;                         /**< Channel count, greater than 0 */
    temsys_real_t sample_period_s;      /**< Sampling period [s], greater than 0 */
    temsys_real_t max_rise_rate_per_s;  /**< Maximum positive rate [sig/s], greater than 0 */
    temsys_real_t max_fall_rate_per_s;  /**< Maximum negative rate [sig/s]. Values <= 0 default to max_rise_rate_per_s */
    temsys_real_t max_accel_per_s2;     /**< Acceleration limit [sig/s²]. Values <= 0 use linear ramp mode */
    temsys_real_t out_min;              /**< Optional lower bound [sig]. Both bounds 0 disable */
    temsys_real_t out_max;              /**< Optional upper bound [sig] */
    temsys_real_t *memory_buffer;       /**< Caller buffer of CTRL_RAMP_BUFFER_SIZE(dim) elements */
} ctrl_ramp_config_t;

/** @cond INTERNAL */
struct ctrl_ramp_t {
    size_t dim;
    temsys_real_t *pos;
    temsys_real_t *vel;
    temsys_real_t *internal_buffer;
    temsys_real_t dt;
    temsys_real_t max_rise_rate;
    temsys_real_t max_fall_rate;
    temsys_real_t max_accel;
    temsys_real_t out_min;
    temsys_real_t out_max;
    temsys_fault_flags_t fault_flags;
    bool clamped;
    bool use_trapezoidal;
    bool is_initialized;
    bool owns_struct;
};
/** @endcond */

typedef struct ctrl_ramp_t ctrl_ramp_storage_t;
typedef struct ctrl_ramp_t *ctrl_ramp_handle_t;
#define CTRL_RAMP_STORAGE_BYTES sizeof(ctrl_ramp_storage_t)

temsys_status_t ctrl_ramp_init(ctrl_ramp_storage_t *storage,
                               const ctrl_ramp_config_t *config,
                               ctrl_ramp_handle_t *ret_ramp);
temsys_status_t ctrl_ramp_deinit(ctrl_ramp_handle_t ramp);

#if TEMSYS_ENABLE_DYNAMIC_ALLOC
temsys_status_t ctrl_ramp_create(const ctrl_ramp_config_t *config, ctrl_ramp_handle_t *ret_ramp);
temsys_status_t ctrl_ramp_destroy(ctrl_ramp_handle_t ramp);
#endif
temsys_status_t ctrl_ramp_reset(ctrl_ramp_handle_t ramp);
temsys_status_t ctrl_ramp_set_value(ctrl_ramp_handle_t ramp, const temsys_real_t *values);
temsys_status_t ctrl_ramp_get_fault_flags(ctrl_ramp_handle_t ramp, temsys_fault_flags_t *out_flags);
temsys_status_t ctrl_ramp_clear_fault_flags(ctrl_ramp_handle_t ramp);

temsys_status_t ctrl_ramp_process(ctrl_ramp_handle_t ramp,
                                  const temsys_real_t *targets,
                                  temsys_real_t *outputs);
temsys_status_t ctrl_ramp_process_scalar(ctrl_ramp_handle_t ramp,
                                         temsys_real_t target,
                                         temsys_real_t *output);

#ifdef __cplusplus
}
#endif
