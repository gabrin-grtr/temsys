# `obs_kalman`

Linear Kalman observer supporting 1D, constant-velocity, and constant-acceleration models with separated predict and update calls.

## Specifications

* **Storage:** `obs_kalman_storage_t`
* **Models:** `OBS_KALMAN_MODEL_1D`, `OBS_KALMAN_MODEL_CV`, and `OBS_KALMAN_MODEL_CA`
* **Covariance stability:** Joseph-form update followed by symmetrization
* **Outlier handling:** optional innovation gating returning `TEMSYS_ERR_FAULT_ACTIVE` and setting `TEMSYS_FAULT_OUT_OF_RANGE`

## Core API

* `obs_kalman_init`, `obs_kalman_deinit`, `obs_kalman_reset`: lifecycle management
* `obs_kalman_predict(obs, dt_s)`: propagate state and covariance by `dt_s` seconds
* `obs_kalman_update(obs, measurement, meas_var_r)`: update position state at index 0
* `obs_kalman_update_state(obs, state_index, measurement, meas_var_r)`: update any individual state component
* `obs_kalman_set_state`, `obs_kalman_get_state`, `obs_kalman_get_covariance`: read or seed state and covariance
* `obs_kalman_get_fault_flags` and `obs_kalman_clear_fault_flags`: sticky fault bitmask access
