/**
 * @file flt_median.c
 * @brief N-dimensional static median filter implementation.
 */

#include "flt_median.h"
#include "temsys_port.h"
#include <string.h>

struct flt_median_t {
    size_t dim;
    size_t window_size;
    size_t head;
    size_t filled;
    temsys_real_t *ring;
    temsys_real_t *scratch;
    temsys_fault_flags_t fault_flags;
    bool is_initialized;
};

TEMSYS_STATIC_ASSERT(sizeof(flt_median_storage_t) >= sizeof(struct flt_median_t), flt_median_storage_size);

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
    dev->dim = config->dim;
    dev->window_size = config->window_size;
    dev->ring = &config->memory_buffer[0];
    dev->scratch = &config->memory_buffer[config->dim * config->window_size];
    memset(dev->ring, 0, sizeof(temsys_real_t) * dev->dim * dev->window_size);
    dev->head = 0u;
    dev->filled = 0u;
    dev->fault_flags = TEMSYS_FAULT_NONE;
    dev->is_initialized = true;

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
