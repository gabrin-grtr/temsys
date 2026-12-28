/**
 * @file flt_complementary_priv.h
 * @brief Private state for flt_complementary.
 */

#pragma once

#include "flt_complementary.h"

struct flt_complementary_t {
    size_t dim;
    flt_complementary_mode_t mode;
    temsys_real_t sample_period_s;
    temsys_real_t alpha;
    temsys_real_t one_minus_alpha;
    temsys_real_t *state;
    temsys_real_t *internal_buffer;
    temsys_fault_flags_t fault_flags;
    bool has_state;
    bool is_initialized;
    bool owns_struct;
};

TEMSYS_STATIC_ASSERT(sizeof(flt_complementary_storage_t) >= sizeof(struct flt_complementary_t),
                     flt_complementary_storage_size);
