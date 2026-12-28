/**
 * @file flt_lpf.h
 * @brief N-dimensional discrete first-order low-pass filter.
 *
 * Smooths noisy sensor signals by attenuating rapid high-frequency fluctuations
 * while preserving slower underlying trends.
 *
 * Difference equation per channel:
 *   y[k] = alpha * u[k] + (1 - alpha) * y[k-1]
 *
 * Cutoff-mode discretization (Backward Euler of H(s) = 1 / (tau*s + 1)):
 *   alpha = (2 * pi * fc * dt) / (1 + 2 * pi * fc * dt)
 *
 * Domains and units:
 *   - alpha: dimensionless in (0.0, 1.0] (1.0 = no filtering)
 *   - cutoff_freq_hz (fc): -3 dB frequency in [Hz] (> 0)
 *   - sample_period_s (dt): sampling period in [s] (> 0)
 */

#pragma once

#include "temsys_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Number of temsys_real_t elements required in config->memory_buffer. */
#define FLT_LPF_BUFFER_SIZE(dim) ((dim) * 2u)
#define FLT_LPF_STORAGE_BYTES    64u

#define FLT_LPF_CONFIG_DEFAULT(dim_val, alpha_val, buf_ptr) \
    {                                                          \
        .dim = (dim_val),                                      \
        .mode = FLT_LPF_INIT_DIRECT,                        \
        .alpha = (alpha_val),                                  \
        .memory_buffer = (buf_ptr)                             \
    }

#define FLT_LPF_CONFIG_CUTOFF(dim_val, fc_hz, dt_s, buf_ptr) \
    {                                                             \
        .dim = (dim_val),                                         \
        .mode = FLT_LPF_INIT_CUTOFF,                           \
        .cutoff_freq_hz = (fc_hz),                                \
        .sample_period_s = (dt_s),                                \
        .memory_buffer = (buf_ptr)                                \
    }

/* Backward-compatibility aliases for v0.1 callers. */
typedef temsys_status_t flt_lpf_status_t;
#define FLT_LPF_OK                TEMSYS_OK
#define FLT_LPF_ERR_INVALID_ARG   TEMSYS_ERR_INVALID_ARG
#define FLT_LPF_ERR_INVALID_STATE TEMSYS_ERR_INVALID_STATE
#define FLT_LPF_ERR_NO_MEM        TEMSYS_ERR_NO_MEM

/* Caller-owned opaque storage for static instantiation. */
typedef struct {
    union {
        void *align_ptr;
        temsys_real_t align_real;
        uint64_t align_u64;
    } _align;
    uint8_t bytes[FLT_LPF_STORAGE_BYTES];
} flt_lpf_storage_t;

typedef enum {
    FLT_LPF_INIT_DIRECT = 0,
    FLT_LPF_INIT_CUTOFF
} flt_lpf_init_mode_t;

typedef struct {
    size_t dim;                              /**< Channel count (> 0) */
    flt_lpf_init_mode_t mode;             /**< Initialization mode (default: DIRECT) */

    /* Direct mode parameters */
    const temsys_real_t *alpha_array;           /**< Per-channel alpha in (0, 1] (size dim, may be NULL) */
    temsys_real_t alpha;                        /**< Scalar alpha in (0, 1] */

    /* Cutoff mode parameters */
    const temsys_real_t *cutoff_freq_hz_array;  /**< Per-channel -3 dB cutoff [Hz] (size dim, may be NULL) */
    temsys_real_t cutoff_freq_hz;               /**< Scalar -3 dB cutoff [Hz] (> 0) */
    temsys_real_t sample_period_s;              /**< Sampling period [s] (> 0) */

    /* Caller-allocated array of FLT_LPF_BUFFER_SIZE(dim) elements.
     * Required for flt_lpf_init(); may be NULL in flt_lpf_create(). */
    temsys_real_t *memory_buffer;
} flt_lpf_config_t;

typedef struct flt_lpf_t *flt_lpf_handle_t;

temsys_status_t flt_lpf_init(flt_lpf_storage_t *storage,
                             const flt_lpf_config_t *config,
                             flt_lpf_handle_t *ret_filter);

temsys_status_t flt_lpf_deinit(flt_lpf_handle_t filter);

#if TEMSYS_ENABLE_DYNAMIC_ALLOC
temsys_status_t flt_lpf_create(const flt_lpf_config_t *config, flt_lpf_handle_t *ret_filter);
temsys_status_t flt_lpf_destroy(flt_lpf_handle_t filter);
#endif

temsys_status_t flt_lpf_reset(flt_lpf_handle_t filter);
temsys_status_t flt_lpf_set_state(flt_lpf_handle_t filter, const temsys_real_t *initial_values);
temsys_status_t flt_lpf_get_output(flt_lpf_handle_t filter, temsys_real_t *out_values);
temsys_status_t flt_lpf_get_fault_flags(flt_lpf_handle_t filter, temsys_fault_flags_t *out_flags);
temsys_status_t flt_lpf_clear_fault_flags(flt_lpf_handle_t filter);

/**
 * @brief Filter an N-dimensional input vector.
 *
 * @param[in]  filter       Filter handle.
 * @param[in]  input        Input samples (size dim).
 * @param[out] out_filtered Filtered outputs (size dim, may be NULL to update state only).
 */
temsys_status_t flt_lpf_process(flt_lpf_handle_t filter, const temsys_real_t *input, temsys_real_t *out_filtered);

/**
 * @brief Single-channel variant of flt_lpf_process() (requires dim == 1).
 */
temsys_status_t flt_lpf_process_scalar(flt_lpf_handle_t filter, temsys_real_t input, temsys_real_t *out_filtered);

#ifdef __cplusplus
}
#endif
