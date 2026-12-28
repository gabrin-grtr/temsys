/**
 * @file flt_lpf_priv.h
 * @brief Private state for flt_lpf.
 */

#pragma once

#include "flt_lpf.h"

struct flt_lpf_t {
    size_t dim;
    temsys_real_t *alpha;
    temsys_real_t *prev_output;
    temsys_real_t *internal_buffer;
    temsys_fault_flags_t fault_flags;
    bool is_initialized;
    bool owns_struct;
};

TEMSYS_STATIC_ASSERT(sizeof(flt_lpf_storage_t) >= sizeof(struct flt_lpf_t), flt_lpf_storage_size);
