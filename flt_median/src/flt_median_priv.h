/**
 * @file flt_median_priv.h
 * @brief Private state for flt_median.
 */

#pragma once

#include "flt_median.h"

struct flt_median_t {
    size_t dim;
    size_t window_size;
    size_t head;
    size_t filled;
    temsys_real_t *ring;
    temsys_real_t *scratch;
    temsys_real_t *internal_buffer;
    temsys_fault_flags_t fault_flags;
    bool is_initialized;
    bool owns_struct;
};

TEMSYS_STATIC_ASSERT(sizeof(flt_median_storage_t) >= sizeof(struct flt_median_t), flt_median_storage_size);
