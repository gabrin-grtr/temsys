/**
 * @file obs_kalman.h
 * @brief Linear Kalman observer for 1D, constant-velocity, and constant-acceleration models.
 *
 * Separates predict and update steps for asynchronous sample rates. Covariance
 * updates use the Joseph form with symmetrization. Optional innovation gating
 * rejects outlier measurements without mutating state.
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
    obs_kalman_model_t model;     /**< State transition model */
    temsys_real_t process_noise;  /**< Process noise intensity [meas²/s] (1D), [meas²/s³] (CV), or [meas²/s⁵] (CA) */
    temsys_real_t initial_cov;    /**< Initial diagonal covariance scalar ([meas²] for position; shared across P diagonal in CV/CA). Zero selects 1.0 */
    temsys_real_t gate_sigma;     /**< Innovation gate in standard deviations [dimensionless]. Values <= 0 disable */
} obs_kalman_config_t;

typedef struct obs_kalman_t *obs_kalman_handle_t;

temsys_status_t obs_kalman_init(obs_kalman_storage_t *storage,
                                const obs_kalman_config_t *config,
                                obs_kalman_handle_t *ret_obs);
temsys_status_t obs_kalman_deinit(obs_kalman_handle_t obs);

#if TEMSYS_ENABLE_DYNAMIC_ALLOC
temsys_status_t obs_kalman_create(const obs_kalman_config_t *config, obs_kalman_handle_t *ret_obs);
temsys_status_t obs_kalman_destroy(obs_kalman_handle_t obs);
#endif
temsys_status_t obs_kalman_reset(obs_kalman_handle_t obs);

temsys_status_t obs_kalman_set_state(obs_kalman_handle_t obs, const temsys_real_t *state);
temsys_status_t obs_kalman_get_state(obs_kalman_handle_t obs, temsys_real_t *out_state);
temsys_status_t obs_kalman_get_covariance(obs_kalman_handle_t obs, temsys_real_t *out_p_row_major);

temsys_status_t obs_kalman_get_fault_flags(obs_kalman_handle_t obs, temsys_fault_flags_t *out_flags);
temsys_status_t obs_kalman_clear_fault_flags(obs_kalman_handle_t obs);

/**
 * @brief Propagate state and covariance forward by dt_s seconds.
 */
temsys_status_t obs_kalman_predict(obs_kalman_handle_t obs, temsys_real_t dt_s);

/**
 * @brief Update position state at index 0 with scalar measurement and variance R.
 *
 * Returns TEMSYS_ERR_FAULT_ACTIVE when innovation gating rejects the measurement.
 */
temsys_status_t obs_kalman_update(obs_kalman_handle_t obs,
                                  temsys_real_t measurement,
                                  temsys_real_t meas_var_r);

/**
 * @brief Update one state component by index: 0 for position, 1 for velocity, 2 for acceleration.
 */
temsys_status_t obs_kalman_update_state(obs_kalman_handle_t obs,
                                        size_t state_index,
                                        temsys_real_t measurement,
                                        temsys_real_t meas_var_r);

#ifdef __cplusplus
}
#endif
