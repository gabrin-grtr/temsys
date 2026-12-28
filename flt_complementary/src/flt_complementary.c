/**
 * @file flt_complementary.c
 * @brief N-dimensional complementary filter implementation.
 */

#include "flt_complementary.h"
#include "flt_complementary_priv.h"
#include "temsys_port.h"
#include <string.h>

#if TEMSYS_ENABLE_DYNAMIC_ALLOC
#include <stdlib.h>
#endif

static temsys_status_t flt_complementary_setup(struct flt_complementary_t *dev,
                                               const flt_complementary_config_t *config,
                                               temsys_real_t *buffer)
{
    if ((config->mode != FLT_COMPLEMENTARY_MODE_DIRECT && config->mode != FLT_COMPLEMENTARY_MODE_INTEGRATE) ||
        !TEMSYS_ISFINITE(config->sample_period_s) || !TEMSYS_ISFINITE(config->alpha) ||
        !TEMSYS_ISFINITE(config->time_constant_s) || config->time_constant_s < (temsys_real_t)0.0) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    temsys_real_t alpha = config->alpha;
    if (config->time_constant_s > (temsys_real_t)0.0) {
        if (config->sample_period_s <= (temsys_real_t)0.0) {
            return TEMSYS_ERR_INVALID_ARG;
        }
        alpha = config->time_constant_s / (config->time_constant_s + config->sample_period_s);
    } else {
        if (alpha < (temsys_real_t)0.0 || alpha > (temsys_real_t)1.0) {
            return TEMSYS_ERR_INVALID_ARG;
        }
        if (config->mode == FLT_COMPLEMENTARY_MODE_INTEGRATE && config->sample_period_s <= (temsys_real_t)0.0) {
            return TEMSYS_ERR_INVALID_ARG;
        }
    }

    dev->dim = config->dim;
    dev->mode = config->mode;
    dev->sample_period_s = config->sample_period_s;
    dev->alpha = alpha;
    dev->one_minus_alpha = (temsys_real_t)1.0 - alpha;
    dev->state = buffer;
    memset(dev->state, 0, sizeof(temsys_real_t) * dev->dim);
    dev->fault_flags = TEMSYS_FAULT_NONE;
    dev->has_state = false;
    dev->is_initialized = true;
    return TEMSYS_OK;
}

temsys_status_t flt_complementary_init(flt_complementary_storage_t *storage,
                                       const flt_complementary_config_t *config,
                                       flt_complementary_handle_t *ret_flt)
{
    if (storage == NULL || config == NULL || ret_flt == NULL ||
        config->dim == 0u || config->memory_buffer == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    memset(storage, 0, sizeof(*storage));
    struct flt_complementary_t *dev = (struct flt_complementary_t *)(void *)storage->bytes;
    dev->internal_buffer = NULL;
    dev->owns_struct = false;

    const temsys_status_t status = flt_complementary_setup(dev, config, config->memory_buffer);
    if (status != TEMSYS_OK) {
        memset(storage, 0, sizeof(*storage));
        return status;
    }

    *ret_flt = dev;
    return TEMSYS_OK;
}

temsys_status_t flt_complementary_deinit(flt_complementary_handle_t flt)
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
temsys_status_t flt_complementary_create(const flt_complementary_config_t *config,
                                         flt_complementary_handle_t *ret_flt)
{
    if (config == NULL || ret_flt == NULL || config->dim == 0u) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    struct flt_complementary_t *dev = (struct flt_complementary_t *)calloc(1u, sizeof(struct flt_complementary_t));
    if (dev == NULL) {
        return TEMSYS_ERR_NO_MEM;
    }

    temsys_real_t *buffer = config->memory_buffer;
    if (buffer == NULL) {
        dev->internal_buffer = (temsys_real_t *)calloc(FLT_COMPLEMENTARY_BUFFER_SIZE(config->dim),
                                                       sizeof(temsys_real_t));
        if (dev->internal_buffer == NULL) {
            free(dev);
            return TEMSYS_ERR_NO_MEM;
        }
        buffer = dev->internal_buffer;
    }

    dev->owns_struct = true;
    const temsys_status_t status = flt_complementary_setup(dev, config, buffer);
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

temsys_status_t flt_complementary_destroy(flt_complementary_handle_t flt)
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

temsys_status_t flt_complementary_reset(flt_complementary_handle_t flt)
{
    if (flt == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!flt->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    memset(flt->state, 0, sizeof(temsys_real_t) * flt->dim);
    flt->fault_flags = TEMSYS_FAULT_NONE;
    flt->has_state = false;
    return TEMSYS_OK;
}

temsys_status_t flt_complementary_get_fault_flags(flt_complementary_handle_t flt, temsys_fault_flags_t *out_flags)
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

temsys_status_t flt_complementary_clear_fault_flags(flt_complementary_handle_t flt)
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

temsys_status_t flt_complementary_process(flt_complementary_handle_t flt,
                                          const temsys_real_t *slow_inputs,
                                          const temsys_real_t *fast_inputs,
                                          temsys_real_t *outputs)
{
    if (flt == NULL || slow_inputs == NULL || fast_inputs == NULL || outputs == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!flt->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

#if TEMSYS_ENABLE_SAFETY_CHECKS
    for (size_t i = 0u; i < flt->dim; ++i) {
        if (!TEMSYS_ISFINITE(slow_inputs[i]) || !TEMSYS_ISFINITE(fast_inputs[i])) {
            flt->fault_flags |= TEMSYS_FAULT_NON_FINITE_INPUT;
            temsys_port_notify_fault("flt_complementary", flt->fault_flags);
            return TEMSYS_ERR_NON_FINITE;
        }
    }
#endif

    if (flt->mode == FLT_COMPLEMENTARY_MODE_DIRECT) {
        for (size_t i = 0u; i < flt->dim; ++i) {
            const temsys_real_t y = (flt->alpha * fast_inputs[i]) + (flt->one_minus_alpha * slow_inputs[i]);
            flt->state[i] = y;
            outputs[i] = y;
        }
    } else {
        if (!flt->has_state) {
            for (size_t i = 0u; i < flt->dim; ++i) {
                flt->state[i] = slow_inputs[i];
                outputs[i] = slow_inputs[i];
            }
        } else {
            for (size_t i = 0u; i < flt->dim; ++i) {
                const temsys_real_t pred = flt->state[i] + (fast_inputs[i] * flt->sample_period_s);
                const temsys_real_t y = (flt->alpha * pred) + (flt->one_minus_alpha * slow_inputs[i]);
                flt->state[i] = y;
                outputs[i] = y;
            }
        }
    }

    flt->has_state = true;
    return TEMSYS_OK;
}

temsys_status_t flt_complementary_process_scalar(flt_complementary_handle_t flt,
                                                 temsys_real_t slow_input,
                                                 temsys_real_t fast_input,
                                                 temsys_real_t *output)
{
    if (flt == NULL || flt->dim != 1u) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    return flt_complementary_process(flt, &slow_input, &fast_input, output);
}
