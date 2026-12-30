/**
 * @file flt_complementary.h
 * @brief Complementary filter combining two signal sources.
 *
 * Direct mode:
 *   y[k] = alpha * fast[k] + (1 - alpha) * slow[k]
 * Integrate mode:
 *   y[k] = alpha * (y[k-1] + fast[k] * dt) + (1 - alpha) * slow[k]
 */

#pragma once

#include "temsys_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Number of temsys_real_t elements required in memory_buffer. */
#define FLT_COMPLEMENTARY_BUFFER_SIZE(dim) (dim)
typedef enum {
    FLT_COMPLEMENTARY_MODE_DIRECT = 0,    /**< Combine direct slow and fast values */
    FLT_COMPLEMENTARY_MODE_INTEGRATE = 1  /**< Integrate fast rate before combining with slow value */
} flt_complementary_mode_t;

typedef struct {
    size_t dim;                         /**< Channel count, greater than 0 */
    flt_complementary_mode_t mode;      /**< Direct or integrating mode */
    temsys_real_t sample_period_s;      /**< Sampling period [s], required for integrate mode or tau > 0 */
    temsys_real_t alpha;                /**< Weight on fast source in [0, 1]. Ignored when tau > 0 */
    temsys_real_t time_constant_s;      /**< Optional time constant [s] for alpha = tau / (tau + dt) */
    temsys_real_t *memory_buffer;       /**< Caller buffer of FLT_COMPLEMENTARY_BUFFER_SIZE(dim) elements */
} flt_complementary_config_t;

/** @cond INTERNAL */
struct flt_complementary_t {
    size_t dim;
    temsys_real_t *state;
    temsys_real_t *internal_buffer;
    temsys_real_t sample_period_s;
    temsys_real_t alpha;
    temsys_real_t one_minus_alpha;
    flt_complementary_mode_t mode;
    temsys_fault_flags_t fault_flags;
    bool has_state;
    bool is_initialized;
    bool owns_struct;
};
/** @endcond */

typedef struct flt_complementary_t flt_complementary_storage_t;
typedef struct flt_complementary_t *flt_complementary_handle_t;
#define FLT_COMPLEMENTARY_STORAGE_BYTES sizeof(flt_complementary_storage_t)

temsys_status_t flt_complementary_init(flt_complementary_storage_t *storage,
                                       const flt_complementary_config_t *config,
                                       flt_complementary_handle_t *ret_flt);
temsys_status_t flt_complementary_deinit(flt_complementary_handle_t flt);

#if TEMSYS_ENABLE_DYNAMIC_ALLOC
temsys_status_t flt_complementary_create(const flt_complementary_config_t *config,
                                         flt_complementary_handle_t *ret_flt);
temsys_status_t flt_complementary_destroy(flt_complementary_handle_t flt);
#endif
temsys_status_t flt_complementary_reset(flt_complementary_handle_t flt);
temsys_status_t flt_complementary_get_fault_flags(flt_complementary_handle_t flt, temsys_fault_flags_t *out_flags);
temsys_status_t flt_complementary_clear_fault_flags(flt_complementary_handle_t flt);

temsys_status_t flt_complementary_process(flt_complementary_handle_t flt,
                                          const temsys_real_t *slow_inputs,
                                          const temsys_real_t *fast_inputs,
                                          temsys_real_t *outputs);
temsys_status_t flt_complementary_process_scalar(flt_complementary_handle_t flt,
                                                 temsys_real_t slow_input,
                                                 temsys_real_t fast_input,
                                                 temsys_real_t *output);

#ifdef __cplusplus
}
#endif
