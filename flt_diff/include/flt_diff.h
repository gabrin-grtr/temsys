/**
 * @file flt_diff.h
 * @brief N-dimensional filtered discrete differentiator.
 *
 * Backward-Euler discretization of D(s) = s / (tau_d * s + 1):
 *   d[k] = a * d[k-1] + b * (x[k] - x[k-1])
 *   a = tau_d / (tau_d + dt)
 *   b = 1 / (tau_d + dt)
 *
 * Reduces to finite difference when tau_d is 0.
 */

#pragma once

#include "temsys_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Number of temsys_real_t elements required in memory_buffer. */
#define FLT_DIFF_BUFFER_SIZE(dim) ((dim) * 2u)
#define FLT_DIFF_STORAGE_BYTES    128u

typedef struct {
    union {
        void *align_ptr;
        temsys_real_t align_real;
        uint64_t align_u64;
    } _align;
    uint8_t bytes[FLT_DIFF_STORAGE_BYTES];
} flt_diff_storage_t;

typedef struct {
    size_t dim;                    /**< Channel count, greater than 0 */
    temsys_real_t sample_period_s; /**< Sampling period [s], greater than 0 */
    temsys_real_t filter_tau_s;    /**< Low-pass time constant [s]. Zero gives raw finite difference */
    temsys_real_t *memory_buffer;  /**< Caller buffer of FLT_DIFF_BUFFER_SIZE(dim) elements */
} flt_diff_config_t;

typedef struct flt_diff_t *flt_diff_handle_t;

temsys_status_t flt_diff_init(flt_diff_storage_t *storage,
                              const flt_diff_config_t *config,
                              flt_diff_handle_t *ret_flt);
temsys_status_t flt_diff_deinit(flt_diff_handle_t flt);

#if TEMSYS_ENABLE_DYNAMIC_ALLOC
temsys_status_t flt_diff_create(const flt_diff_config_t *config, flt_diff_handle_t *ret_flt);
temsys_status_t flt_diff_destroy(flt_diff_handle_t flt);
#endif
temsys_status_t flt_diff_reset(flt_diff_handle_t flt);
temsys_status_t flt_diff_get_fault_flags(flt_diff_handle_t flt, temsys_fault_flags_t *out_flags);
temsys_status_t flt_diff_clear_fault_flags(flt_diff_handle_t flt);

temsys_status_t flt_diff_process(flt_diff_handle_t flt,
                                 const temsys_real_t *inputs,
                                 temsys_real_t *outputs);
temsys_status_t flt_diff_process_scalar(flt_diff_handle_t flt,
                                        temsys_real_t input,
                                        temsys_real_t *output);

#ifdef __cplusplus
}
#endif
