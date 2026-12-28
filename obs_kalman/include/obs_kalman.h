/**
 * @file obs_kalman.h
 * @brief Fixed low-order linear Kalman observer (1D, CV, CA) with separated
 *        asynchronous predict(dt) / update(z, R), Joseph-form covariance
 *        stability, and innovation gating for outlier rejection.
 */

#pragma once

#include "temsys_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define OBS_KALMAN_MAX_DIM       3u
#define OBS_KALMAN_STORAGE_BYTES 256u

typedef struct {
    union {
        void *align_ptr;
        temsys_real_t align_real;
        uint64_t align_u64;
    } _align;
    uint8_t bytes[OBS_KALMAN_STORAGE_BYTES];
} obs_kalman_storage_t;

typedef enum {
    OBS_KALMAN_MODEL_1D = 1, /**< Scalar state: [x] */
    OBS_KALMAN_MODEL_CV = 2, /**< Constant velocity: [x, v] */
    OBS_KALMAN_MODEL_CA = 3  /**< Constant acceleration: [x, v, a] */
} obs_kalman_model_t;

typedef struct {
    obs_kalman_model_t model;     /**< Dynamic model (1D, CV, or CA) */
    temsys_real_t process_noise;  /**< Process noise intensity q (>= 0) */
    temsys_real_t initial_cov;    /**< Initial diagonal covariance (> 0; 0 defaults to 1.0) */
    temsys_real_t gate_sigma;     /**< Innovation gating in sigmas (<= 0 disables; e.g., 3.0..5.0) */
} obs_kalman_config_t;

typedef struct obs_kalman_t *obs_kalman_handle_t;

temsys_status_t obs_kalman_init(obs_kalman_storage_t *storage,
                                const obs_kalman_config_t *config,
                                obs_kalman_handle_t *ret_obs);
temsys_status_t obs_kalman_deinit(obs_kalman_handle_t obs);
temsys_status_t obs_kalman_reset(obs_kalman_handle_t obs);

temsys_status_t obs_kalman_set_state(obs_kalman_handle_t obs, const temsys_real_t *state);
temsys_status_t obs_kalman_get_state(obs_kalman_handle_t obs, temsys_real_t *out_state);
temsys_status_t obs_kalman_get_covariance(obs_kalman_handle_t obs, temsys_real_t *out_p_row_major);

temsys_status_t obs_kalman_get_fault_flags(obs_kalman_handle_t obs, temsys_fault_flags_t *out_flags);
temsys_status_t obs_kalman_clear_fault_flags(obs_kalman_handle_t obs);

/**
 * @brief Propagate state and covariance forward by variable dt_s [s] (> 0).
 */
temsys_status_t obs_kalman_predict(obs_kalman_handle_t obs, temsys_real_t dt_s);

/**
 * @brief Update primary state (index 0, position) with scalar measurement z and variance R (> 0).
 *        Returns TEMSYS_ERR_FAULT_ACTIVE if rejected by innovation gating.
 */
temsys_status_t obs_kalman_update(obs_kalman_handle_t obs,
                                  temsys_real_t measurement,
                                  temsys_real_t meas_var_r);

/**
 * @brief Update any single state component (0=pos, 1=vel, 2=accel) for multi-rate sensor fusion.
 */
temsys_status_t obs_kalman_update_state(obs_kalman_handle_t obs,
                                        size_t state_index,
                                        temsys_real_t measurement,
                                        temsys_real_t meas_var_r);

#ifdef __cplusplus
}
#endif
