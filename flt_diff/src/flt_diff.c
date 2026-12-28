/**
 * @file flt_diff.c
 * @brief Filtered discrete differentiator implementation.
 */

#include "flt_diff.h"
#include "flt_diff_priv.h"
#include "temsys_port.h"
#include <string.h>

#if TEMSYS_ENABLE_DYNAMIC_ALLOC
#include <stdlib.h>
#endif

static temsys_status_t flt_diff_setup(struct flt_diff_t *dev,
                                      const flt_diff_config_t *config,
                                      temsys_real_t *buffer)
{
    if (!TEMSYS_ISFINITE(config->sample_period_s) || config->sample_period_s <= (temsys_real_t)0.0 ||
        !TEMSYS_ISFINITE(config->filter_tau_s) || config->filter_tau_s < (temsys_real_t)0.0) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    dev->dim = config->dim;
    const temsys_real_t denom = config->filter_tau_s + config->sample_period_s;
    dev->coeff_a = config->filter_tau_s / denom;
    dev->coeff_b = (temsys_real_t)1.0 / denom;
    dev->prev_x = &buffer[0];
    dev->prev_d = &buffer[config->dim];
    memset(dev->prev_x, 0, sizeof(temsys_real_t) * dev->dim * 2u);
    dev->fault_flags = TEMSYS_FAULT_NONE;
    dev->has_prev = false;
    dev->is_initialized = true;
    return TEMSYS_OK;
}

temsys_status_t flt_diff_init(flt_diff_storage_t *storage,
                              const flt_diff_config_t *config,
                              flt_diff_handle_t *ret_flt)
{
    if (storage == NULL || config == NULL || ret_flt == NULL ||
        config->dim == 0u || config->memory_buffer == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    memset(storage, 0, sizeof(*storage));
    struct flt_diff_t *dev = (struct flt_diff_t *)(void *)storage->bytes;
    dev->internal_buffer = NULL;
    dev->owns_struct = false;

    const temsys_status_t status = flt_diff_setup(dev, config, config->memory_buffer);
    if (status != TEMSYS_OK) {
        memset(storage, 0, sizeof(*storage));
        return status;
    }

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

#if TEMSYS_ENABLE_DYNAMIC_ALLOC
temsys_status_t flt_diff_create(const flt_diff_config_t *config, flt_diff_handle_t *ret_flt)
{
    if (config == NULL || ret_flt == NULL || config->dim == 0u) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    struct flt_diff_t *dev = (struct flt_diff_t *)calloc(1u, sizeof(struct flt_diff_t));
    if (dev == NULL) {
        return TEMSYS_ERR_NO_MEM;
    }

    temsys_real_t *buffer = config->memory_buffer;
    if (buffer == NULL) {
        dev->internal_buffer = (temsys_real_t *)calloc(FLT_DIFF_BUFFER_SIZE(config->dim), sizeof(temsys_real_t));
        if (dev->internal_buffer == NULL) {
            free(dev);
            return TEMSYS_ERR_NO_MEM;
        }
        buffer = dev->internal_buffer;
    }

    dev->owns_struct = true;
    const temsys_status_t status = flt_diff_setup(dev, config, buffer);
    if (status != TEMSYS_OK) {
        if (dev->internal_buffer != NULL) {
            free(dev->internal_buffer);
        }
        free(dev);
        return status;
    }

    *ret_flt = dev;
    return TEMSYS_OK;
}

temsys_status_t flt_diff_destroy(flt_diff_handle_t flt)
{
    if (flt == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!flt->owns_struct) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    flt->is_initialized = false;
    if (flt->internal_buffer != NULL) {
        free(flt->internal_buffer);
    }
    free(flt);
    return TEMSYS_OK;
}
#endif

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
