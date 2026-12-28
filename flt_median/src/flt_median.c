/**
 * @file flt_median.c
 * @brief N-dimensional static median filter implementation.
 */

#include "flt_median.h"
#include "flt_median_priv.h"
#include "temsys_port.h"
#include <string.h>

#if TEMSYS_ENABLE_DYNAMIC_ALLOC
#include <stdlib.h>
#endif

static void flt_median_sort(temsys_real_t *arr, size_t n)
{
    for (size_t i = 1u; i < n; ++i) {
        const temsys_real_t key = arr[i];
        size_t j = i;
        while (j > 0u && arr[j - 1u] > key) {
            arr[j] = arr[j - 1u];
            --j;
        }
        arr[j] = key;
    }
}

static temsys_status_t flt_median_setup(struct flt_median_t *dev,
                                        const flt_median_config_t *config,
                                        temsys_real_t *buffer)
{
    dev->dim = config->dim;
    dev->window_size = config->window_size;
    dev->ring = &buffer[0];
    dev->scratch = &buffer[config->dim * config->window_size];
    memset(dev->ring, 0, sizeof(temsys_real_t) * dev->dim * dev->window_size);
    dev->head = 0u;
    dev->filled = 0u;
    dev->fault_flags = TEMSYS_FAULT_NONE;
    dev->is_initialized = true;
    return TEMSYS_OK;
}

temsys_status_t flt_median_init(flt_median_storage_t *storage,
                                const flt_median_config_t *config,
                                flt_median_handle_t *ret_flt)
{
    if (storage == NULL || config == NULL || ret_flt == NULL ||
        config->dim == 0u || config->window_size < 3u ||
        (config->window_size % 2u) == 0u || config->memory_buffer == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    memset(storage, 0, sizeof(*storage));
    struct flt_median_t *dev = (struct flt_median_t *)(void *)storage->bytes;
    dev->internal_buffer = NULL;
    dev->owns_struct = false;

    const temsys_status_t status = flt_median_setup(dev, config, config->memory_buffer);
    if (status != TEMSYS_OK) {
        memset(storage, 0, sizeof(*storage));
        return status;
    }

    *ret_flt = dev;
    return TEMSYS_OK;
}

temsys_status_t flt_median_deinit(flt_median_handle_t flt)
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
temsys_status_t flt_median_create(const flt_median_config_t *config, flt_median_handle_t *ret_flt)
{
    if (config == NULL || ret_flt == NULL ||
        config->dim == 0u || config->window_size < 3u ||
        (config->window_size % 2u) == 0u) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    struct flt_median_t *dev = (struct flt_median_t *)calloc(1u, sizeof(struct flt_median_t));
    if (dev == NULL) {
        return TEMSYS_ERR_NO_MEM;
    }

    temsys_real_t *buffer = config->memory_buffer;
    if (buffer == NULL) {
        dev->internal_buffer = (temsys_real_t *)calloc(FLT_MEDIAN_BUFFER_SIZE(config->dim, config->window_size),
                                                       sizeof(temsys_real_t));
        if (dev->internal_buffer == NULL) {
            free(dev);
            return TEMSYS_ERR_NO_MEM;
        }
        buffer = dev->internal_buffer;
    }

    dev->owns_struct = true;
    const temsys_status_t status = flt_median_setup(dev, config, buffer);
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

temsys_status_t flt_median_destroy(flt_median_handle_t flt)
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

temsys_status_t flt_median_reset(flt_median_handle_t flt)
{
    if (flt == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!flt->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    memset(flt->ring, 0, sizeof(temsys_real_t) * flt->dim * flt->window_size);
    flt->head = 0u;
    flt->filled = 0u;
    flt->fault_flags = TEMSYS_FAULT_NONE;
    return TEMSYS_OK;
}

temsys_status_t flt_median_get_fault_flags(flt_median_handle_t flt, temsys_fault_flags_t *out_flags)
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

temsys_status_t flt_median_clear_fault_flags(flt_median_handle_t flt)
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

temsys_status_t flt_median_process(flt_median_handle_t flt,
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
            temsys_port_notify_fault("flt_median", flt->fault_flags);
            return TEMSYS_ERR_NON_FINITE;
        }
    }
#endif

    const size_t win = flt->window_size;
    if (flt->filled < win) {
        flt->filled += 1u;
    }

    for (size_t ch = 0u; ch < flt->dim; ++ch) {
        temsys_real_t *ch_ring = &flt->ring[ch * win];
        ch_ring[flt->head] = inputs[ch];

        for (size_t k = 0u; k < flt->filled; ++k) {
            flt->scratch[k] = ch_ring[k];
        }
        flt_median_sort(flt->scratch, flt->filled);

        if ((flt->filled % 2u) == 1u) {
            outputs[ch] = flt->scratch[flt->filled / 2u];
        } else {
            outputs[ch] = (flt->scratch[(flt->filled / 2u) - 1u] + flt->scratch[flt->filled / 2u]) * (temsys_real_t)0.5;
        }
    }

    flt->head = (flt->head + 1u) % win;
    return TEMSYS_OK;
}

temsys_status_t flt_median_process_scalar(flt_median_handle_t flt,
                                          temsys_real_t input,
                                          temsys_real_t *output)
{
    if (flt == NULL || flt->dim != 1u) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    return flt_median_process(flt, &input, output);
}
