/**
 * @file ctrl_ramp.h
 * @brief N-dimensional setpoint ramp limiter and trapezoidal velocity/accel profiler.
 */

#pragma once

#include "temsys_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define CTRL_RAMP_BUFFER_SIZE(dim) ((dim) * 2u)
#define CTRL_RAMP_STORAGE_BYTES    128u

typedef struct {
    union {
        void *align_ptr;
        temsys_real_t align_real;
        uint64_t align_u64;
    } _align;
    uint8_t bytes[CTRL_RAMP_STORAGE_BYTES];
} ctrl_ramp_storage_t;

typedef struct {
    size_t dim;                         /**< Channel count (> 0) */
    temsys_real_t sample_period_s;      /**< Sampling period [s] (> 0) */
    temsys_real_t max_rise_rate_per_s;  /**< Max positive rate [units/s] (> 0) */
    temsys_real_t max_fall_rate_per_s;  /**< Max negative rate magnitude [units/s]; <= 0 mirrors rise rate */
    temsys_real_t max_accel_per_s2;     /**< Optional acceleration limit [units/s^2]; <= 0 = simple ramp */
    temsys_real_t out_min;              /**< Optional lower bound; both 0 disables clamping */
    temsys_real_t out_max;              /**< Optional upper bound */
    temsys_real_t *memory_buffer;       /**< Caller buffer of CTRL_RAMP_BUFFER_SIZE(dim) */
} ctrl_ramp_config_t;

typedef struct ctrl_ramp_t *ctrl_ramp_handle_t;

temsys_status_t ctrl_ramp_init(ctrl_ramp_storage_t *storage,
                               const ctrl_ramp_config_t *config,
                               ctrl_ramp_handle_t *ret_ramp);
temsys_status_t ctrl_ramp_deinit(ctrl_ramp_handle_t ramp);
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
