/**
 * @file ctrl_onoff_priv.h
 * @brief Private state for ctrl_onoff.
 */

#pragma once

#include "ctrl_onoff.h"

struct ctrl_onoff_t {
    size_t dim;
    temsys_real_t dt;
    temsys_real_t half_hyst;
    temsys_real_t on_output;
    temsys_real_t off_output;
    temsys_real_t safe_output;
    temsys_real_t min_on_time_s;
    temsys_real_t min_off_time_s;
    temsys_real_t meas_min;
    temsys_real_t meas_max;
    temsys_real_t *is_on;      /* 0.0 or 1.0 per channel */
    temsys_real_t *dwell_time; /* Elapsed time in current state [s] */
    temsys_real_t *internal_buffer;
    temsys_fault_flags_t fault_flags;
    bool invert;
    bool meas_limits_enabled;
    bool is_safe_state;
    bool is_initialized;
    bool owns_struct;
};

TEMSYS_STATIC_ASSERT(sizeof(ctrl_onoff_storage_t) >= sizeof(struct ctrl_onoff_t), ctrl_onoff_storage_size);
