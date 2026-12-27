/**
 * @file filter_lpf_priv.h
 * @brief Private state for filter_lpf.
 */

#pragma once

#include "filter_lpf.h"

struct filter_lpf_t {
    size_t dim;
    temsys_real_t *alpha;
    temsys_real_t *prev_output;
    temsys_real_t *internal_buffer;
    temsys_fault_flags_t fault_flags;
    bool is_initialized;
    bool owns_struct;
};

TEMSYS_STATIC_ASSERT(sizeof(filter_lpf_storage_t) >= sizeof(struct filter_lpf_t), filter_lpf_storage_size);
