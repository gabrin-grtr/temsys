/**
 * @file ctrl_leadlag_priv.h
 * @brief Private state for ctrl_leadlag.
 */

#pragma once

#include "ctrl_leadlag.h"

struct ctrl_leadlag_t {
    size_t dim;
    temsys_real_t b0;
    temsys_real_t b1;
    temsys_real_t a1;
    temsys_real_t out_min;
    temsys_real_t out_max;
    temsys_real_t *prev_in;
    temsys_real_t *prev_out;
    temsys_real_t *internal_buffer;
    temsys_fault_flags_t fault_flags;
    bool clamped;
    bool is_initialized;
    bool owns_struct;
};

TEMSYS_STATIC_ASSERT(sizeof(ctrl_leadlag_storage_t) >= sizeof(struct ctrl_leadlag_t), ctrl_leadlag_storage_size);
