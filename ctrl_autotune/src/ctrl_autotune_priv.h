/**
 * @file ctrl_autotune_priv.h
 * @brief Private state for ctrl_autotune.
 */

#pragma once

#include "ctrl_autotune.h"

#define CTRL_AUTOTUNE_HISTORY_CAP 32u

struct ctrl_autotune_t {
    ctrl_autotune_method_t method;
    ctrl_autotune_rule_t rule;
    temsys_real_t dt;
    temsys_real_t setpoint;
    temsys_real_t bias_output;
    temsys_real_t output_step;
    temsys_real_t half_hyst;
    temsys_real_t filter_tau_s;
    temsys_real_t filter_alpha;
    temsys_real_t safe_output;
    temsys_real_t out_min;
    temsys_real_t out_max;
    temsys_real_t meas_min;
    temsys_real_t meas_max;
    temsys_real_t timeout_s;
    temsys_real_t closed_loop_tau_s;
    temsys_real_t settle_band_ratio;
    temsys_real_t settle_hold_s;
    size_t min_cycles;

    ctrl_autotune_state_t state;
    temsys_fault_flags_t fault_flags;
    ctrl_autotune_result_t result;

    temsys_real_t elapsed_s;
    temsys_real_t filtered_y;
    bool has_filtered_y;

    /* Relay tracking state */
    bool relay_high;
    bool relay_started;
    size_t cycles_seen;
    temsys_real_t cycle_t_high;
    temsys_real_t cycle_t_low;
    temsys_real_t cycle_y_max;
    temsys_real_t cycle_y_min;
    temsys_real_t sum_amp;
    temsys_real_t sum_period;
    temsys_real_t sum_t_high;
    temsys_real_t sum_t_low;
    temsys_real_t u_high;
    temsys_real_t u_low;

    /* Step FOPDT tracking state */
    bool step_started;
    temsys_real_t step_y0;
    temsys_real_t step_du;
    temsys_real_t step_ref_y;
    temsys_real_t step_hold_s;
    size_t step_sample_idx;
    size_t hist_stride;
    size_t hist_count;
    temsys_real_t hist_t[CTRL_AUTOTUNE_HISTORY_CAP];
    temsys_real_t hist_y[CTRL_AUTOTUNE_HISTORY_CAP];

    bool out_clamped;
    bool meas_limits_enabled;
    bool is_initialized;
    bool owns_struct;
};

TEMSYS_STATIC_ASSERT(sizeof(ctrl_autotune_storage_t) >= sizeof(struct ctrl_autotune_t),
                     ctrl_autotune_storage_size);
