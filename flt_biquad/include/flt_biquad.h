/**
 * @file flt_biquad.h
 * @brief Cascaded second-order sections IIR filter.
 *
 * Difference equation per section with a0 normalized to 1:
 *   H(z) = (b0 + b1*z^-1 + b2*z^-2) / (1 + a1*z^-1 + a2*z^-2)
 *
 * Uses a first-order update when every section has b2 == 0 and a2 == 0.
 */

#pragma once

#include "temsys_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Number of temsys_real_t elements required in memory_buffer. */
#define FLT_BIQUAD_BUFFER_SIZE(dim, num_sections) (((num_sections) * 5u) + ((dim) * (num_sections) * 2u))
typedef struct {
    temsys_real_t b0;
    temsys_real_t b1;
    temsys_real_t b2;
    temsys_real_t a1;
    temsys_real_t a2;
} flt_biquad_section_t;

typedef struct {
    size_t dim;                           /**< Channel count, greater than 0 */
    size_t num_sections;                  /**< Number of cascaded sections, greater than 0 */
    const flt_biquad_section_t *sections; /**< Coefficient array of length num_sections */
    temsys_real_t *memory_buffer;         /**< Caller buffer of FLT_BIQUAD_BUFFER_SIZE(dim, num_sections) elements */
} flt_biquad_config_t;

/** @cond INTERNAL */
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
/** @endcond */

typedef struct flt_biquad_t flt_biquad_storage_t;
typedef struct flt_biquad_t *flt_biquad_handle_t;
#define FLT_BIQUAD_STORAGE_BYTES sizeof(flt_biquad_storage_t)

temsys_status_t flt_biquad_init(flt_biquad_storage_t *storage,
                                const flt_biquad_config_t *config,
                                flt_biquad_handle_t *ret_flt);
temsys_status_t flt_biquad_deinit(flt_biquad_handle_t flt);

#if TEMSYS_ENABLE_DYNAMIC_ALLOC
temsys_status_t flt_biquad_create(const flt_biquad_config_t *config, flt_biquad_handle_t *ret_flt);
temsys_status_t flt_biquad_destroy(flt_biquad_handle_t flt);
#endif
temsys_status_t flt_biquad_reset(flt_biquad_handle_t flt);
temsys_status_t flt_biquad_get_fault_flags(flt_biquad_handle_t flt, temsys_fault_flags_t *out_flags);
temsys_status_t flt_biquad_clear_fault_flags(flt_biquad_handle_t flt);

temsys_status_t flt_biquad_process(flt_biquad_handle_t flt,
                                   const temsys_real_t *inputs,
                                   temsys_real_t *outputs);
temsys_status_t flt_biquad_process_scalar(flt_biquad_handle_t flt,
                                          temsys_real_t input,
                                          temsys_real_t *output);

#ifdef __cplusplus
}
#endif
