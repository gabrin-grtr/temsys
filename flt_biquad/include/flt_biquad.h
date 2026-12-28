/**
 * @file flt_biquad.h
 * @brief N-dimensional cascaded second-order sections (SOS / biquad) IIR filter.
 *
 * Covers higher-order LPF, HPF, bandpass, notch, and shelf responses via
 * externally supplied normalized coefficients (a0 == 1):
 *   H(z) = (b0 + b1*z^-1 + b2*z^-2) / (1 + a1*z^-1 + a2*z^-2)
 *
 * Automatically resolves a first-order fast path at init when all sections
 * satisfy b2 == 0 and a2 == 0.
 */

#pragma once

#include "temsys_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define FLT_BIQUAD_BUFFER_SIZE(dim, num_sections) (((num_sections) * 5u) + ((dim) * (num_sections) * 2u))
#define FLT_BIQUAD_STORAGE_BYTES                  96u

typedef struct {
    union {
        void *align_ptr;
        temsys_real_t align_real;
        uint64_t align_u64;
    } _align;
    uint8_t bytes[FLT_BIQUAD_STORAGE_BYTES];
} flt_biquad_storage_t;

typedef struct {
    temsys_real_t b0;
    temsys_real_t b1;
    temsys_real_t b2;
    temsys_real_t a1;
    temsys_real_t a2;
} flt_biquad_section_t;

typedef struct {
    size_t dim;                           /**< Channel count (> 0) */
    size_t num_sections;                  /**< Number of cascaded SOS stages (> 0) */
    const flt_biquad_section_t *sections; /**< Array of num_sections coefficients */
    temsys_real_t *memory_buffer;         /**< Caller buffer of FLT_BIQUAD_BUFFER_SIZE(dim, num_sections) */
} flt_biquad_config_t;

typedef struct flt_biquad_t *flt_biquad_handle_t;

temsys_status_t flt_biquad_init(flt_biquad_storage_t *storage,
                                const flt_biquad_config_t *config,
                                flt_biquad_handle_t *ret_flt);
temsys_status_t flt_biquad_deinit(flt_biquad_handle_t flt);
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
