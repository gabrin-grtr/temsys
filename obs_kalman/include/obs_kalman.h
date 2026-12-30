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
/* Number of temsys_real_t elements required in config->history_buffer. */
#define OBS_KALMAN_HISTORY_BUFFER_SIZE(history_len) ((history_len) * 16u)

typedef enum {
    OBS_KALMAN_MODEL_1D = 1, /**< Scalar state: [x] */
    OBS_KALMAN_MODEL_CV = 2, /**< Constant velocity: [x, v] */
    OBS_KALMAN_MODEL_CA = 3  /**< Constant acceleration: [x, v, a] */
} obs_kalman_model_t;

typedef struct {
    size_t history_len;            /**< Optional history capacity in recorded steps for delayed updates [samples]. Zero disables */
    temsys_real_t *history_buffer; /**< Caller-owned buffer of OBS_KALMAN_HISTORY_BUFFER_SIZE(history_len) elements; NULL when history_len == 0 */
    temsys_real_t process_noise;   /**< Process noise intensity [meas²/s] (1D), [meas²/s³] (CV), or [meas²/s⁵] (CA) */
    temsys_real_t initial_cov;     /**< Initial diagonal covariance [meas²] for position, applied across the P diagonal. Zero selects 1.0 */
    temsys_real_t gate_sigma;      /**< Innovation gate in standard deviations [dimensionless]. Values <= 0 disable */
    obs_kalman_model_t model;      /**< State transition model */
} obs_kalman_config_t;

/** @cond INTERNAL */
struct obs_kalman_t {
    size_t dim;
    temsys_real_t *history_buf;
    size_t history_len;
    size_t history_head;
    size_t history_count;
    temsys_real_t q_intensity;
    temsys_real_t init_cov;
    temsys_real_t gate_sigma_sq;
    temsys_real_t x[OBS_KALMAN_MAX_DIM];
    temsys_real_t p[OBS_KALMAN_MAX_DIM][OBS_KALMAN_MAX_DIM];
    obs_kalman_model_t model;
    temsys_fault_flags_t fault_flags;
    bool is_initialized;
    bool owns_struct;
    bool owns_history;
};
/** @endcond */

typedef struct obs_kalman_t obs_kalman_storage_t;
typedef struct obs_kalman_t *obs_kalman_handle_t;
#define OBS_KALMAN_STORAGE_BYTES sizeof(obs_kalman_storage_t)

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

/**
 * @brief Apply a delayed scalar measurement by rewinding to the closest stored snapshot and re-propagating.
 *
 * Requires history_len > 0 when delay_s > 0. Returns TEMSYS_ERR_NOT_SUPPORTED
 * when history is disabled, or TEMSYS_ERR_FAULT_ACTIVE if delay_s exceeds the
 * buffered time span or innovation gating rejects the measurement.
 */
temsys_status_t obs_kalman_update_delayed(obs_kalman_handle_t obs,
                                          size_t state_index,
                                          temsys_real_t measurement,
                                          temsys_real_t meas_var_r,
                                          temsys_real_t delay_s);

#ifdef __cplusplus
}
#endif
