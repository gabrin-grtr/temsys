/**
 * @file filter_abg_priv.h
 * @brief Private state for filter_abg.
 */

#pragma once

#include "filter_abg.h"

struct filter_abg_t {
    size_t dim;
    temsys_real_t sample_period_s;

    temsys_real_t dt_half_sq;
    temsys_real_t inv_dt;
    temsys_real_t inv_half_dt_sq;

    temsys_real_t *position;
    temsys_real_t *velocity;
    temsys_real_t *acceleration;
    temsys_real_t *alpha;
    temsys_real_t *beta;
    temsys_real_t *gamma;

    temsys_real_t *internal_buffer;
    temsys_fault_flags_t fault_flags;
    bool is_initialized;
    bool owns_struct;
};

TEMSYS_STATIC_ASSERT(sizeof(filter_abg_storage_t) >= sizeof(struct filter_abg_t), filter_abg_storage_size);
