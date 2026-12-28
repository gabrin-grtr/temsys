/**
 * @file ctrl_ramp_priv.h
 * @brief Private state for ctrl_ramp.
 */

#pragma once

#include "ctrl_ramp.h"

struct ctrl_ramp_t {
    size_t dim;
    temsys_real_t dt;
    temsys_real_t max_rise_rate;
    temsys_real_t max_fall_rate;
    temsys_real_t max_accel;
    temsys_real_t out_min;
    temsys_real_t out_max;
    temsys_real_t *pos;
    temsys_real_t *vel;
    temsys_real_t *internal_buffer;
    temsys_fault_flags_t fault_flags;
    bool clamped;
    bool use_trapezoidal;
    bool is_initialized;
    bool owns_struct;
};

TEMSYS_STATIC_ASSERT(sizeof(ctrl_ramp_storage_t) >= sizeof(struct ctrl_ramp_t), ctrl_ramp_storage_size);
