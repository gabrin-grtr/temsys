/**
 * @file filter_ema_priv.h
 * @brief Private state for filter_ema.
 */

#pragma once

#include "filter_ema.h"

struct filter_ema_t {
    size_t dim;
    temsys_real_t *alpha;
    temsys_real_t *average;
    temsys_real_t *internal_buffer;
    temsys_fault_flags_t fault_flags;
    bool is_initialized;
    bool owns_struct;
};

TEMSYS_STATIC_ASSERT(sizeof(filter_ema_storage_t) >= sizeof(struct filter_ema_t), filter_ema_storage_size);
