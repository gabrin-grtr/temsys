/**
 * @file flt_ema_priv.h
 * @brief Private state for flt_ema.
 */

#pragma once

#include "flt_ema.h"

struct flt_ema_t {
    size_t dim;
    temsys_real_t *alpha;
    temsys_real_t *average;
    temsys_real_t *internal_buffer;
    temsys_fault_flags_t fault_flags;
    bool is_initialized;
    bool owns_struct;
};

TEMSYS_STATIC_ASSERT(sizeof(flt_ema_storage_t) >= sizeof(struct flt_ema_t), flt_ema_storage_size);
