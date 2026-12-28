/**
 * @file flt_biquad_priv.h
 * @brief Private state for flt_biquad.
 */

#pragma once

#include "flt_biquad.h"

struct flt_biquad_t {
    size_t dim;
    size_t num_sections;
    temsys_real_t *coeffs; /* 5 * num_sections: [b0, b1, b2, a1, a2] */
    temsys_real_t *state;  /* 2 * dim * num_sections: [z1, z2] */
    temsys_real_t *internal_buffer;
    temsys_fault_flags_t fault_flags;
    bool all_first_order;
    bool is_initialized;
    bool owns_struct;
};

TEMSYS_STATIC_ASSERT(sizeof(flt_biquad_storage_t) >= sizeof(struct flt_biquad_t), flt_biquad_storage_size);
