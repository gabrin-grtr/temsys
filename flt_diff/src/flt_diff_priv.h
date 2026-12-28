/**
 * @file flt_diff_priv.h
 * @brief Private state for flt_diff.
 */

#pragma once

#include "flt_diff.h"

struct flt_diff_t {
    size_t dim;
    temsys_real_t coeff_a;
    temsys_real_t coeff_b;
    temsys_real_t *prev_x;
    temsys_real_t *prev_d;
    temsys_real_t *internal_buffer;
    temsys_fault_flags_t fault_flags;
    bool has_prev;
    bool is_initialized;
    bool owns_struct;
};

TEMSYS_STATIC_ASSERT(sizeof(flt_diff_storage_t) >= sizeof(struct flt_diff_t), flt_diff_storage_size);
