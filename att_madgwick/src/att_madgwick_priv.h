/**
 * @file att_madgwick_priv.h
 * @brief Private state for att_madgwick.
 */

#pragma once

#include "att_madgwick.h"

struct att_madgwick_t {
    temsys_real_t sample_period_s;
    temsys_real_t beta;
    att_madgwick_axis_remap_t remap;
    att_quat_t q;
    temsys_fault_flags_t fault_flags;
    bool is_initialized;
    bool owns_struct;
};

TEMSYS_STATIC_ASSERT(sizeof(att_madgwick_storage_t) >= sizeof(struct att_madgwick_t), att_madgwick_storage_size);
