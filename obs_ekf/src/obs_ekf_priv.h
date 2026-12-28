/**
 * @file obs_ekf_priv.h
 * @brief Private state for obs_ekf.
 */

#pragma once

#include "obs_ekf.h"

struct obs_ekf_t {
    size_t dim;
    obs_ekf_predict_fn_t predict_fn;
    void *user_ctx;
    temsys_real_t q_std[OBS_EKF_MAX_DIM];
    temsys_real_t init_std[OBS_EKF_MAX_DIM];
    temsys_real_t gate_sigma_sq;
    temsys_real_t x[OBS_EKF_MAX_DIM];
    temsys_real_t s[OBS_EKF_MAX_DIM][OBS_EKF_MAX_DIM];
    temsys_fault_flags_t fault_flags;
    bool is_initialized;
    bool owns_struct;
};

TEMSYS_STATIC_ASSERT(sizeof(obs_ekf_storage_t) >= sizeof(struct obs_ekf_t), obs_ekf_storage_size);
