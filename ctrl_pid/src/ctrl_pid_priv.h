/**
 * @file ctrl_pid_priv.h
 * @brief Private state structure for ctrl_pid.
 */

#pragma once

#include "ctrl_pid.h"

struct ctrl_pid_t {
    size_t dim;
    temsys_real_t sample_period_s;
    temsys_real_t inv_sample_period;
    temsys_real_t max_rate_per_s;
    temsys_real_t safe_output;

    temsys_real_t *internal_buffer;
    temsys_real_t *integral_accum;
    temsys_real_t *prev_measurement;
    temsys_real_t *prev_output;
    temsys_real_t *kp;
    temsys_real_t *ki;
    temsys_real_t *kd;
    temsys_real_t *out_min;
    temsys_real_t *out_max;

    temsys_fault_flags_t fault_flags;
    bool is_initialized;
    bool is_safe_state;
    bool has_prev_output;
    bool owns_struct;
};

TEMSYS_STATIC_ASSERT(sizeof(ctrl_pid_storage_t) >= sizeof(struct ctrl_pid_t), ctrl_pid_storage_size);
