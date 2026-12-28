/**
 * @file flt_diff.h
 * @brief N-dimensional band-limited discrete differentiator.
 *
 * Approximates D(s) = s / (tau_d * s + 1) using backward Euler:
 *   d[k] = a * d[k-1] + b * (x[k] - x[k-1])
 *   a = tau_d / (tau_d + dt),  b = 1 / (tau_d + dt)
 * When tau_d == 0, collapses cleanly to raw finite difference (x[k] - x[k-1]) / dt.
 */

#pragma once

#include "temsys_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define FLT_DIFF_BUFFER_SIZE(dim) ((dim) * 2u)
#define FLT_DIFF_STORAGE_BYTES    96u

typedef struct {
    union {
        void *align_ptr;
        temsys_real_t align_real;
        uint64_t align_u64;
    } _align;
    uint8_t bytes[FLT_DIFF_STORAGE_BYTES];
} flt_diff_storage_t;

typedef struct {
    size_t dim;                   /**< Channel count (> 0) */
    temsys_real_t sample_period_s;/**< Sampling period [s] (> 0) */
    temsys_real_t filter_tau_s;   /**< Low-pass time constant [s] (>= 0; 0 = raw difference) */
    temsys_real_t *memory_buffer; /**< Caller buffer of FLT_DIFF_BUFFER_SIZE(dim) */
} flt_diff_config_t;

typedef struct flt_diff_t *flt_diff_handle_t;

temsys_status_t flt_diff_init(flt_diff_storage_t *storage,
                              const flt_diff_config_t *config,
                              flt_diff_handle_t *ret_flt);
temsys_status_t flt_diff_deinit(flt_diff_handle_t flt);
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
