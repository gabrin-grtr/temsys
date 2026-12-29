/**
 * @file flt_notch.h
 * @brief Biquad notch filter parameterized by center frequency and Q.
 */

#pragma once

#include "temsys_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Number of temsys_real_t elements required in memory_buffer. */
#define FLT_NOTCH_BUFFER_SIZE(dim) ((dim) * 2u)
typedef struct {
    size_t dim;                   /**< Channel count, greater than 0 */
    temsys_real_t sample_rate_hz; /**< Sampling rate [Hz], greater than 0 */
    temsys_real_t center_freq_hz; /**< Notch frequency [Hz], strictly between 0 and sample_rate_hz / 2 */
    temsys_real_t q_factor;       /**< Quality factor, greater than 0 */
    temsys_real_t *memory_buffer; /**< Caller buffer of FLT_NOTCH_BUFFER_SIZE(dim) elements */
} flt_notch_config_t;

/** @cond INTERNAL */
struct flt_notch_t {
    size_t dim;
    temsys_real_t *state; /* 2 * dim: [z1, z2] */
    temsys_real_t *internal_buffer;
    temsys_real_t sample_rate_hz;
    temsys_real_t b0;
    temsys_real_t b1;
    temsys_real_t b2;
    temsys_real_t a1;
    temsys_real_t a2;
    temsys_fault_flags_t fault_flags;
    bool is_initialized;
    bool owns_struct;
};
/** @endcond */

typedef struct flt_notch_t flt_notch_storage_t;
typedef struct flt_notch_t *flt_notch_handle_t;
#define FLT_NOTCH_STORAGE_BYTES sizeof(flt_notch_storage_t)

temsys_status_t flt_notch_init(flt_notch_storage_t *storage,
                               const flt_notch_config_t *config,
                               flt_notch_handle_t *ret_flt);
temsys_status_t flt_notch_deinit(flt_notch_handle_t flt);

#if TEMSYS_ENABLE_DYNAMIC_ALLOC
temsys_status_t flt_notch_create(const flt_notch_config_t *config, flt_notch_handle_t *ret_flt);
temsys_status_t flt_notch_destroy(flt_notch_handle_t flt);
#endif
temsys_status_t flt_notch_reset(flt_notch_handle_t flt);
temsys_status_t flt_notch_set_frequency(flt_notch_handle_t flt,
                                        temsys_real_t center_freq_hz,
                                        temsys_real_t q_factor);
temsys_status_t flt_notch_get_fault_flags(flt_notch_handle_t flt, temsys_fault_flags_t *out_flags);
temsys_status_t flt_notch_clear_fault_flags(flt_notch_handle_t flt);

temsys_status_t flt_notch_process(flt_notch_handle_t flt,
                                  const temsys_real_t *inputs,
                                  temsys_real_t *outputs);
temsys_status_t flt_notch_process_scalar(flt_notch_handle_t flt,
                                         temsys_real_t input,
                                         temsys_real_t *output);

#ifdef __cplusplus
}
#endif
