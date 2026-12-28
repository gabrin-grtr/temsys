/**
 * @file flt_ema.h
 * @brief N-dimensional exponential moving average (EMA) filter.
 *
 * Computes a running weighted average that reacts faster to recent samples
 * than to older ones, using a fixed memory footprint independent of window length.
 *
 * Difference equation per channel:
 *   S[k] = alpha * Y[k] + (1 - alpha) * S[k-1]
 *
 * Window-mode conversion:
 *   alpha = 2 / (N + 1), where N = window_samples >= 1
 *
 * Domains:
 *   - alpha: dimensionless in (0.0, 1.0] (1.0 = pass-through)
 *   - window_samples (N): integer sample count >= 1
 */

#pragma once

#include "temsys_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Number of temsys_real_t elements required in config->memory_buffer. */
#define FLT_EMA_BUFFER_SIZE(dim) ((dim) * 2u)
#define FLT_EMA_STORAGE_BYTES    64u

#define FLT_EMA_CONFIG_DEFAULT(dim_val, alpha_val, buf_ptr) \
    {                                                          \
        .dim = (dim_val),                                      \
        .mode = FLT_EMA_INIT_ALPHA,                         \
        .alpha = (alpha_val),                                  \
        .memory_buffer = (buf_ptr)                             \
    }

#define FLT_EMA_CONFIG_WINDOW(dim_val, window_n, buf_ptr) \
    {                                                        \
        .dim = (dim_val),                                    \
        .mode = FLT_EMA_INIT_WINDOW,                      \
        .window_samples = (window_n),                        \
        .memory_buffer = (buf_ptr)                           \
    }

/* Backward-compatibility aliases for v0.1 callers. */
typedef temsys_status_t flt_ema_status_t;
#define FLT_EMA_OK                TEMSYS_OK
#define FLT_EMA_ERR_INVALID_ARG   TEMSYS_ERR_INVALID_ARG
#define FLT_EMA_ERR_INVALID_STATE TEMSYS_ERR_INVALID_STATE
#define FLT_EMA_ERR_NO_MEM        TEMSYS_ERR_NO_MEM

/* Caller-owned opaque storage for static instantiation. */
typedef struct {
    union {
        void *align_ptr;
        temsys_real_t align_real;
        uint64_t align_u64;
    } _align;
    uint8_t bytes[FLT_EMA_STORAGE_BYTES];
} flt_ema_storage_t;

typedef enum {
    FLT_EMA_INIT_ALPHA = 0,
    FLT_EMA_INIT_WINDOW
} flt_ema_init_mode_t;

typedef struct {
    size_t dim;                           /**< Channel count (> 0) */
    flt_ema_init_mode_t mode;          /**< Initialization mode (default: ALPHA) */

    /* Alpha mode parameters */
    const temsys_real_t *alpha_array;        /**< Per-channel alpha in (0, 1] (size dim, may be NULL) */
    temsys_real_t alpha;                     /**< Scalar alpha in (0, 1] */

    /* Window mode parameters: alpha = 2 / (N + 1) */
    const uint32_t *window_samples_array; /**< Per-channel window length N >= 1 (size dim, may be NULL) */
    uint32_t window_samples;              /**< Scalar window length N >= 1 */

    /* Caller-allocated array of FLT_EMA_BUFFER_SIZE(dim) elements.
     * Required for flt_ema_init(); may be NULL in flt_ema_create(). */
    temsys_real_t *memory_buffer;
} flt_ema_config_t;

typedef struct flt_ema_t *flt_ema_handle_t;

temsys_status_t flt_ema_init(flt_ema_storage_t *storage,
                             const flt_ema_config_t *config,
                             flt_ema_handle_t *ret_filter);

temsys_status_t flt_ema_deinit(flt_ema_handle_t filter);

#if TEMSYS_ENABLE_DYNAMIC_ALLOC
temsys_status_t flt_ema_create(const flt_ema_config_t *config, flt_ema_handle_t *ret_filter);
temsys_status_t flt_ema_destroy(flt_ema_handle_t filter);
#endif

temsys_status_t flt_ema_reset(flt_ema_handle_t filter);
temsys_status_t flt_ema_set_state(flt_ema_handle_t filter, const temsys_real_t *initial_values);
temsys_status_t flt_ema_get_average(flt_ema_handle_t filter, temsys_real_t *out_averages);
temsys_status_t flt_ema_get_fault_flags(flt_ema_handle_t filter, temsys_fault_flags_t *out_flags);
temsys_status_t flt_ema_clear_fault_flags(flt_ema_handle_t filter);

/**
 * @brief Filter an N-dimensional sample vector.
 *
 * @param[in]  filter       Filter handle.
 * @param[in]  samples      Input samples (size dim).
 * @param[out] out_averages Filtered outputs (size dim, may be NULL to update state only).
 */
temsys_status_t flt_ema_process(flt_ema_handle_t filter, const temsys_real_t *samples, temsys_real_t *out_averages);

/**
 * @brief Single-channel variant of flt_ema_process() (requires dim == 1).
 */
temsys_status_t flt_ema_process_scalar(flt_ema_handle_t filter, temsys_real_t sample, temsys_real_t *out_average);

#ifdef __cplusplus
}
#endif
