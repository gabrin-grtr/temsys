/**
 * @file flt_abg.h
 * @brief N-dimensional Alpha-Beta-Gamma (ABG) kinematic tracking filter.
 *
 * Estimates smooth position, velocity, and acceleration from noisy position
 * measurements alone, without matrix inversions or covariance storage.
 *
 * Kinematic prediction and innovation update per channel (dt = sample_period_s):
 *   x_pred = x[k-1] + dt * v[k-1] + 0.5 * dt^2 * a[k-1]
 *   v_pred = v[k-1] + dt * a[k-1]
 *   r      = z[k] - x_pred
 *   x[k]   = x_pred + alpha * r
 *   v[k]   = v_pred + (beta / dt) * r
 *   a[k]   = a[k-1] + (2 * gamma / dt^2) * r
 *
 * Domains and units:
 *   - sample_period_s (dt): [s] (> 0)
 *   - position: [unit], velocity: [unit/s], acceleration: [unit/s^2]
 *   - direct gains: alpha in (0, 1), beta > 0, gamma > 0, and 2*alpha + beta + 0.5*gamma < 4
 *   - statistical mode: lambda = dt^2 * maneuverability / measurement_noise (> 0)
 */

#pragma once

#include "temsys_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Number of temsys_real_t elements required in config->memory_buffer. */
#define FLT_ABG_BUFFER_SIZE(dim) ((dim) * 6u)
#define FLT_ABG_STORAGE_BYTES    128u

#define FLT_ABG_CONFIG_DEFAULT(dim_val, dt_s, a_val, b_val, g_val, buf_ptr) \
    {                                                                          \
        .dim = (dim_val),                                                      \
        .mode = FLT_ABG_INIT_DIRECT,                                        \
        .sample_period_s = (dt_s),                                             \
        .direct = { .alpha = (a_val), .beta = (b_val), .gamma = (g_val) },     \
        .memory_buffer = (buf_ptr)                                             \
    }

/* Backward-compatibility aliases for v0.1 callers. */
typedef temsys_status_t flt_abg_status_t;
#define FLT_ABG_OK                TEMSYS_OK
#define FLT_ABG_ERR_INVALID_ARG   TEMSYS_ERR_INVALID_ARG
#define FLT_ABG_ERR_INVALID_STATE TEMSYS_ERR_INVALID_STATE
#define FLT_ABG_ERR_NO_MEM        TEMSYS_ERR_NO_MEM

/* Caller-owned opaque storage for static instantiation. */
typedef struct {
    union {
        void *align_ptr;
        temsys_real_t align_real;
        uint64_t align_u64;
    } _align;
    uint8_t bytes[FLT_ABG_STORAGE_BYTES];
} flt_abg_storage_t;

typedef enum {
    FLT_ABG_INIT_DIRECT = 0,
    FLT_ABG_INIT_STATISTICAL
} flt_abg_init_mode_t;

typedef struct {
    size_t dim;                   /**< Channel count (> 0) */
    flt_abg_init_mode_t mode;  /**< Initialization mode (default: DIRECT) */
    temsys_real_t sample_period_s;   /**< Sampling period [s] (> 0) */

    struct {
        const temsys_real_t *alpha_array; /**< Per-channel alpha (size dim, may be NULL) */
        const temsys_real_t *beta_array;  /**< Per-channel beta (size dim, may be NULL) */
        const temsys_real_t *gamma_array; /**< Per-channel gamma (size dim, may be NULL) */
        temsys_real_t alpha;              /**< Scalar position gain in (0, 1) */
        temsys_real_t beta;               /**< Scalar velocity gain (> 0) */
        temsys_real_t gamma;              /**< Scalar acceleration gain (> 0) */
    } direct;

    /* Tracking index lambda = (dt^2 * maneuverability) / measurement_noise */
    struct {
        const temsys_real_t *maneuverability_array;   /**< Process acceleration std/scale (size dim, may be NULL) */
        const temsys_real_t *measurement_noise_array; /**< Measurement noise variance (size dim, may be NULL) */
        temsys_real_t maneuverability;                /**< Scalar maneuverability (> 0) */
        temsys_real_t measurement_noise;              /**< Scalar measurement noise variance (> 0) */
    } statistical;

    /* Caller-allocated array of FLT_ABG_BUFFER_SIZE(dim) elements.
     * Required for flt_abg_init(); may be NULL in flt_abg_create(). */
    temsys_real_t *memory_buffer;
} flt_abg_config_t;

typedef struct {
    temsys_real_t *position;     /**< Position array (size dim, may be NULL) */
    temsys_real_t *velocity;     /**< Velocity array (size dim, may be NULL) */
    temsys_real_t *acceleration; /**< Acceleration array (size dim, may be NULL) */
} flt_abg_output_t;

typedef struct {
    temsys_real_t position;
    temsys_real_t velocity;
    temsys_real_t acceleration;
} flt_abg_output_scalar_t;

typedef flt_abg_output_t flt_abg_output_nd_t;
typedef flt_abg_output_t flt_abg_state_nd_t;
typedef flt_abg_output_scalar_t flt_abg_output_1d_t;
typedef flt_abg_output_scalar_t flt_abg_state_1d_t;

typedef struct flt_abg_t *flt_abg_handle_t;

temsys_status_t flt_abg_init(flt_abg_storage_t *storage,
                             const flt_abg_config_t *config,
                             flt_abg_handle_t *ret_filter);

temsys_status_t flt_abg_deinit(flt_abg_handle_t filter);

#if TEMSYS_ENABLE_DYNAMIC_ALLOC
temsys_status_t flt_abg_create(const flt_abg_config_t *config, flt_abg_handle_t *ret_filter);
temsys_status_t flt_abg_destroy(flt_abg_handle_t filter);
#endif

temsys_status_t flt_abg_reset(flt_abg_handle_t filter);

temsys_status_t flt_abg_set_state(flt_abg_handle_t filter,
                                  const temsys_real_t *position,
                                  const temsys_real_t *velocity,
                                  const temsys_real_t *acceleration);

temsys_status_t flt_abg_set_state_scalar(flt_abg_handle_t filter,
                                         temsys_real_t position,
                                         temsys_real_t velocity,
                                         temsys_real_t acceleration);

temsys_status_t flt_abg_get_state(flt_abg_handle_t filter, flt_abg_output_t *out_state);
temsys_status_t flt_abg_get_state_scalar(flt_abg_handle_t filter, flt_abg_output_scalar_t *out_state);
temsys_status_t flt_abg_get_coefficients(flt_abg_handle_t filter, temsys_real_t *alpha, temsys_real_t *beta, temsys_real_t *gamma);
temsys_status_t flt_abg_get_fault_flags(flt_abg_handle_t filter, temsys_fault_flags_t *out_flags);
temsys_status_t flt_abg_clear_fault_flags(flt_abg_handle_t filter);

temsys_status_t flt_abg_process(flt_abg_handle_t filter,
                                const temsys_real_t *raw_position,
                                flt_abg_output_t *out_state);

temsys_status_t flt_abg_process_scalar(flt_abg_handle_t filter,
                                       temsys_real_t raw_position,
                                       flt_abg_output_scalar_t *out_state);

#ifdef __cplusplus
}
#endif
