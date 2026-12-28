/**
 * @file flt_median.h
 * @brief N-dimensional fixed-window median filter for outlier rejection.
 */

#pragma once

#include "temsys_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Number of temsys_real_t elements required in memory_buffer. */
#define FLT_MEDIAN_BUFFER_SIZE(dim, win) (((dim) * (win)) + (win))
#define FLT_MEDIAN_STORAGE_BYTES         128u

typedef struct {
    union {
        void *align_ptr;
        temsys_real_t align_real;
        uint64_t align_u64;
    } _align;
    uint8_t bytes[FLT_MEDIAN_STORAGE_BYTES];
} flt_median_storage_t;

typedef struct {
    size_t dim;                   /**< Channel count, greater than 0 */
    size_t window_size;           /**< Odd window length, at least 3 */
    temsys_real_t *memory_buffer; /**< Caller buffer of FLT_MEDIAN_BUFFER_SIZE(dim, window_size) elements */
} flt_median_config_t;

typedef struct flt_median_t *flt_median_handle_t;

temsys_status_t flt_median_init(flt_median_storage_t *storage,
                                const flt_median_config_t *config,
                                flt_median_handle_t *ret_flt);
temsys_status_t flt_median_deinit(flt_median_handle_t flt);

#if TEMSYS_ENABLE_DYNAMIC_ALLOC
temsys_status_t flt_median_create(const flt_median_config_t *config, flt_median_handle_t *ret_flt);
temsys_status_t flt_median_destroy(flt_median_handle_t flt);
#endif
temsys_status_t flt_median_reset(flt_median_handle_t flt);
temsys_status_t flt_median_get_fault_flags(flt_median_handle_t flt, temsys_fault_flags_t *out_flags);
temsys_status_t flt_median_clear_fault_flags(flt_median_handle_t flt);

temsys_status_t flt_median_process(flt_median_handle_t flt,
                                   const temsys_real_t *inputs,
                                   temsys_real_t *outputs);
temsys_status_t flt_median_process_scalar(flt_median_handle_t flt,
                                          temsys_real_t input,
                                          temsys_real_t *output);

#ifdef __cplusplus
}
#endif
