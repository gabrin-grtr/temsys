/**
 * @file obs_ekf.h
 * @brief Square-root Extended Kalman Filter for nonlinear state estimation.
 *
 * Propagates the Cholesky factor S (where P = S * S^T) via scaled Givens QR
 * during prediction and applies Potter's square-root update for sequential
 * scalar measurements, preserving symmetry and positive semi-definiteness.
 */

#pragma once

#include "temsys_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define OBS_EKF_MAX_DIM       6u
/**
 * @brief State transition callback computing x_{k|k-1} = f(x, u, dt) and Jacobian F (dim x dim, row-major).
 */
typedef temsys_status_t (*obs_ekf_predict_fn_t)(const temsys_real_t *x,
                                                const temsys_real_t *u,
                                                temsys_real_t dt_s,
                                                temsys_real_t *out_x_next,
                                                temsys_real_t *out_f_row_major,
                                                void *user_ctx);

/**
 * @brief Scalar observation callback computing h(x) and Jacobian row H (length dim).
 */
typedef temsys_status_t (*obs_ekf_meas_fn_t)(const temsys_real_t *x,
                                             temsys_real_t *out_h,
                                             temsys_real_t *out_h_row,
                                             void *user_ctx);

typedef struct {
    size_t dim;                              /**< State vector dimension [states] in [1, OBS_EKF_MAX_DIM] */
    obs_ekf_predict_fn_t predict_fn;         /**< State transition and Jacobian callback */
    void *user_ctx;                          /**< Optional context pointer passed to predict_fn; may be NULL */
    const temsys_real_t *process_noise_std;  /**< Optional per-state process noise std dev array of length dim [state/√s], scaled by sqrt(dt) */
    const temsys_real_t *initial_std;        /**< Optional per-state initial std dev array of length dim [state] */
    temsys_real_t process_noise_std_scalar;  /**< Scalar process noise std dev [state/√s] used when process_noise_std is NULL */
    temsys_real_t initial_std_scalar;        /**< Scalar initial std dev [state] used when initial_std is NULL. Zero selects 1.0 */
    temsys_real_t gate_sigma;                /**< Innovation gate in standard deviations [dimensionless]. Values <= 0 disable */
} obs_ekf_config_t;

/** @cond INTERNAL */
struct obs_ekf_t {
    size_t dim;
    obs_ekf_predict_fn_t predict_fn;
    void *user_ctx;
    temsys_real_t q_std[OBS_EKF_MAX_DIM];
    temsys_real_t init_std[OBS_EKF_MAX_DIM];
    temsys_real_t gate_sigma_sq;
    temsys_real_t x[OBS_EKF_MAX_DIM];
    temsys_real_t s[OBS_EKF_MAX_DIM][OBS_EKF_MAX_DIM];
    temsys_real_t work[OBS_EKF_MAX_DIM * OBS_EKF_MAX_DIM];
    temsys_fault_flags_t fault_flags;
    bool is_initialized;
    bool owns_struct;
};
/** @endcond */

typedef struct obs_ekf_t obs_ekf_storage_t;
typedef struct obs_ekf_t *obs_ekf_handle_t;
#define OBS_EKF_STORAGE_BYTES sizeof(obs_ekf_storage_t)

temsys_status_t obs_ekf_init(obs_ekf_storage_t *storage,
                             const obs_ekf_config_t *config,
                             obs_ekf_handle_t *ret_ekf);
temsys_status_t obs_ekf_deinit(obs_ekf_handle_t ekf);

#if TEMSYS_ENABLE_DYNAMIC_ALLOC
temsys_status_t obs_ekf_create(const obs_ekf_config_t *config, obs_ekf_handle_t *ret_ekf);
temsys_status_t obs_ekf_destroy(obs_ekf_handle_t ekf);
#endif

temsys_status_t obs_ekf_reset(obs_ekf_handle_t ekf);
temsys_status_t obs_ekf_set_state(obs_ekf_handle_t ekf, const temsys_real_t *state);
temsys_status_t obs_ekf_get_state(obs_ekf_handle_t ekf, temsys_real_t *out_state);
temsys_status_t obs_ekf_get_covariance(obs_ekf_handle_t ekf, temsys_real_t *out_p_row_major);

#if TEMSYS_ENABLE_DIAGNOSTICS
temsys_status_t obs_ekf_get_sqrt_covariance(obs_ekf_handle_t ekf, temsys_real_t *out_s_row_major);
#endif

temsys_status_t obs_ekf_get_fault_flags(obs_ekf_handle_t ekf, temsys_fault_flags_t *out_flags);
temsys_status_t obs_ekf_clear_fault_flags(obs_ekf_handle_t ekf);

/**
 * @brief Propagate state and square-root covariance factor forward by dt_s seconds.
 */
temsys_status_t obs_ekf_predict(obs_ekf_handle_t ekf,
                                const temsys_real_t *control_u,
                                temsys_real_t dt_s);

/**
 * @brief Apply one scalar measurement update using Potter's square-root formulation.
 *
 * Returns TEMSYS_ERR_FAULT_ACTIVE without mutating state when innovation gating
 * rejects the measurement.
 */
temsys_status_t obs_ekf_update_scalar(obs_ekf_handle_t ekf,
                                      temsys_real_t measurement,
                                      temsys_real_t meas_std_r,
                                      obs_ekf_meas_fn_t meas_fn,
                                      void *user_ctx);

#ifdef __cplusplus
}
#endif
