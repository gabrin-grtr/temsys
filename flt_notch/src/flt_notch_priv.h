/**
 * @file flt_notch_priv.h
 * @brief Private state for flt_notch.
 */

#pragma once

#include "flt_notch.h"

struct flt_notch_t {
    size_t dim;
    temsys_real_t sample_rate_hz;
    temsys_real_t b0;
    temsys_real_t b1;
    temsys_real_t b2;
    temsys_real_t a1;
    temsys_real_t a2;
    temsys_real_t *state; /* 2 * dim: [z1, z2] */
    temsys_real_t *internal_buffer;
    temsys_fault_flags_t fault_flags;
    bool is_initialized;
    bool owns_struct;
};

TEMSYS_STATIC_ASSERT(sizeof(flt_notch_storage_t) >= sizeof(struct flt_notch_t), flt_notch_storage_size);
