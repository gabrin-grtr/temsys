/**
 * @file ctrl_imc_priv.h
 * @brief Private state for ctrl_imc.
 */

#pragma once

#include "ctrl_imc.h"

struct ctrl_imc_t {
    size_t dim;
    ctrl_imc_order_t order;
    temsys_real_t sample_period_s;
    temsys_real_t max_rate_per_s;
    temsys_real_t safe_output;
    temsys_real_t meas_min;
    temsys_real_t meas_max;
    uint32_t stale_sample_limit;
    temsys_real_t stale_sample_epsilon;

    temsys_real_t *internal_buffer;
    temsys_real_t *prev_output;
    temsys_real_t *prev_error;
    temsys_real_t *prev_error2;
    temsys_real_t *prev_du;
    temsys_real_t *prev_measurement;
    temsys_real_t *k1;
    temsys_real_t *k2;
    temsys_real_t *k3;
    temsys_real_t *k_du;
    temsys_real_t *plant_gain;
    temsys_real_t *plant_time_constant_s;
    temsys_real_t *plant_a1;
    temsys_real_t *plant_a2;
    temsys_real_t *control_time_constant_s;
    temsys_real_t *stale_count;
    temsys_real_t *out_min;
    temsys_real_t *out_max;

    temsys_fault_flags_t fault_flags;
    ctrl_imc_mode_t mode;
    bool meas_limits_enabled;
    bool auto_safe_on_fault;
    bool is_initialized;
    bool is_safe_state;
    bool has_prev_output;
    bool has_prev_measurement;
    bool owns_struct;
};

TEMSYS_STATIC_ASSERT(sizeof(ctrl_imc_storage_t) >= sizeof(struct ctrl_imc_t), ctrl_imc_storage_size);
