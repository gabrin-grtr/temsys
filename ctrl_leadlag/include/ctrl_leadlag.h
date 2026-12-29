/**
 * @file ctrl_leadlag.h
 * @brief Lead-lag compensator discretized with Tustin.
 *
 * Transfer function per channel:
 *   C(s) = gain * (tau_zero * s + 1) / (tau_pole * s + 1)
 */

#pragma once

#include "temsys_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Number of temsys_real_t elements required in memory_buffer. */
#define CTRL_LEADLAG_BUFFER_SIZE(dim) ((dim) * 2u)
typedef struct {
    size_t dim;                    /**< Channel count, greater than 0 */
    temsys_real_t sample_period_s; /**< Sampling period [s], greater than 0 */
    temsys_real_t gain;            /**< Static DC gain [dimensionless] */
    temsys_real_t tau_zero_s;      /**< Zero time constant [s], non-negative */
    temsys_real_t tau_pole_s;      /**< Pole time constant [s], non-negative */
    temsys_real_t out_min;         /**< Optional lower bound [sig]. Both bounds 0 disable */
    temsys_real_t out_max;         /**< Optional upper bound [sig] */
    temsys_real_t *memory_buffer;  /**< Caller buffer of CTRL_LEADLAG_BUFFER_SIZE(dim) elements */
} ctrl_leadlag_config_t;

/** @cond INTERNAL */
struct ctrl_leadlag_t {
    size_t dim;
    temsys_real_t *prev_in;
    temsys_real_t *prev_out;
    temsys_real_t *internal_buffer;
    temsys_real_t b0;
    temsys_real_t b1;
    temsys_real_t a1;
    temsys_real_t out_min;
    temsys_real_t out_max;
    temsys_fault_flags_t fault_flags;
    bool clamped;
    bool is_initialized;
    bool owns_struct;
};
/** @endcond */

typedef struct ctrl_leadlag_t ctrl_leadlag_storage_t;
typedef struct ctrl_leadlag_t *ctrl_leadlag_handle_t;
#define CTRL_LEADLAG_STORAGE_BYTES sizeof(ctrl_leadlag_storage_t)

temsys_status_t ctrl_leadlag_init(ctrl_leadlag_storage_t *storage,
                                  const ctrl_leadlag_config_t *config,
                                  ctrl_leadlag_handle_t *ret_ctrl);
temsys_status_t ctrl_leadlag_deinit(ctrl_leadlag_handle_t ctrl);

#if TEMSYS_ENABLE_DYNAMIC_ALLOC
temsys_status_t ctrl_leadlag_create(const ctrl_leadlag_config_t *config, ctrl_leadlag_handle_t *ret_ctrl);
temsys_status_t ctrl_leadlag_destroy(ctrl_leadlag_handle_t ctrl);
#endif
temsys_status_t ctrl_leadlag_reset(ctrl_leadlag_handle_t ctrl);
temsys_status_t ctrl_leadlag_get_fault_flags(ctrl_leadlag_handle_t ctrl, temsys_fault_flags_t *out_flags);
temsys_status_t ctrl_leadlag_clear_fault_flags(ctrl_leadlag_handle_t ctrl);

temsys_status_t ctrl_leadlag_process(ctrl_leadlag_handle_t ctrl,
                                     const temsys_real_t *inputs,
                                     temsys_real_t *outputs);
temsys_status_t ctrl_leadlag_process_scalar(ctrl_leadlag_handle_t ctrl,
                                            temsys_real_t input,
                                            temsys_real_t *output);

#ifdef __cplusplus
}
#endif
