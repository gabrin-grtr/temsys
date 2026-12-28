/**
 * @file flt_diff.c
 * @brief N-dimensional band-limited discrete differentiator implementation.
 */

#include "flt_diff.h"
#include "temsys_port.h"
#include <string.h>

struct flt_diff_t {
    size_t dim;
    temsys_real_t coeff_a;
    temsys_real_t coeff_b;
    temsys_real_t *prev_x;
    temsys_real_t *prev_d;
    temsys_fault_flags_t fault_flags;
    bool has_prev;
    bool is_initialized;
};

TEMSYS_STATIC_ASSERT(sizeof(flt_diff_storage_t) >= sizeof(struct flt_diff_t), flt_diff_storage_size);

temsys_status_t flt_diff_init(flt_diff_storage_t *storage,
                              const flt_diff_config_t *config,
                              flt_diff_handle_t *ret_flt)
{
    if (storage == NULL || config == NULL || ret_flt == NULL ||
        config->dim == 0u || config->memory_buffer == NULL ||
        !TEMSYS_ISFINITE(config->sample_period_s) || config->sample_period_s <= (temsys_real_t)0.0 ||
        !TEMSYS_ISFINITE(config->filter_tau_s) || config->filter_tau_s < (temsys_real_t)0.0) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    memset(storage, 0, sizeof(*storage));
    struct flt_diff_t *dev = (struct flt_diff_t *)(void *)storage->bytes;
    dev->dim = config->dim;
    const temsys_real_t denom = config->filter_tau_s + config->sample_period_s;
    dev->coeff_a = config->filter_tau_s / denom;
    dev->coeff_b = (temsys_real_t)1.0 / denom;
    dev->prev_x = &config->memory_buffer[0];
    dev->prev_d = &config->memory_buffer[config->dim];
    memset(dev->prev_x, 0, sizeof(temsys_real_t) * dev->dim * 2u);
    dev->fault_flags = TEMSYS_FAULT_NONE;
    dev->has_prev = false;
    dev->is_initialized = true;

    *ret_flt = dev;
    return TEMSYS_OK;
}

temsys_status_t flt_diff_deinit(flt_diff_handle_t flt)
{
    if (flt == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!flt->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    flt->is_initialized = false;
    return TEMSYS_OK;
}

temsys_status_t flt_diff_reset(flt_diff_handle_t flt)
{
    if (flt == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!flt->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    memset(flt->prev_x, 0, sizeof(temsys_real_t) * flt->dim * 2u);
    flt->fault_flags = TEMSYS_FAULT_NONE;
    flt->has_prev = false;
    return TEMSYS_OK;
}

temsys_status_t flt_diff_get_fault_flags(flt_diff_handle_t flt, temsys_fault_flags_t *out_flags)
{
    if (flt == NULL || out_flags == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!flt->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    *out_flags = flt->fault_flags;
    return TEMSYS_OK;
}

temsys_status_t flt_diff_clear_fault_flags(flt_diff_handle_t flt)
{
    if (flt == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!flt->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    flt->fault_flags = TEMSYS_FAULT_NONE;
    return TEMSYS_OK;
}

temsys_status_t flt_diff_process(flt_diff_handle_t flt,
                                 const temsys_real_t *inputs,
                                 temsys_real_t *outputs)
{
    if (flt == NULL || inputs == NULL || outputs == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!flt->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

#if TEMSYS_ENABLE_SAFETY_CHECKS
    for (size_t i = 0u; i < flt->dim; ++i) {
        if (!TEMSYS_ISFINITE(inputs[i])) {
            flt->fault_flags |= TEMSYS_FAULT_NON_FINITE_INPUT;
            temsys_port_notify_fault("flt_diff", flt->fault_flags);
            return TEMSYS_ERR_NON_FINITE;
        }
    }
#endif

    if (!flt->has_prev) {
        for (size_t i = 0u; i < flt->dim; ++i) {
            flt->prev_x[i] = inputs[i];
            flt->prev_d[i] = (temsys_real_t)0.0;
            outputs[i] = (temsys_real_t)0.0;
        }
        flt->has_prev = true;
        return TEMSYS_OK;
    }

    for (size_t i = 0u; i < flt->dim; ++i) {
        const temsys_real_t d = (flt->coeff_a * flt->prev_d[i]) + (flt->coeff_b * (inputs[i] - flt->prev_x[i]));
        flt->prev_x[i] = inputs[i];
        flt->prev_d[i] = d;
        outputs[i] = d;
    }
    return TEMSYS_OK;
}

temsys_status_t flt_diff_process_scalar(flt_diff_handle_t flt,
                                        temsys_real_t input,
                                        temsys_real_t *output)
{
    if (flt == NULL || flt->dim != 1u) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    return flt_diff_process(flt, &input, output);
}
