/**
 * @file obs_kalman_priv.h
 * @brief Private state for obs_kalman.
 */

#pragma once

#include "obs_kalman.h"

struct obs_kalman_t {
    obs_kalman_model_t model;
    size_t dim;
    temsys_real_t q_intensity;
    temsys_real_t init_cov;
    temsys_real_t gate_sigma_sq;
    temsys_real_t x[OBS_KALMAN_MAX_DIM];
    temsys_real_t p[OBS_KALMAN_MAX_DIM][OBS_KALMAN_MAX_DIM];
    temsys_real_t *history_buf;
    size_t history_len;
    size_t history_head;
    size_t history_count;
    temsys_fault_flags_t fault_flags;
    bool is_initialized;
    bool owns_struct;
    bool owns_history;
};

TEMSYS_STATIC_ASSERT(sizeof(obs_kalman_storage_t) >= sizeof(struct obs_kalman_t), obs_kalman_storage_size);
