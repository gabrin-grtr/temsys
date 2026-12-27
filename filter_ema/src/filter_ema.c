/**
 * @file filter_ema.c
 * @brief N-dimensional exponential moving average filter implementation.
 */

#include "filter_ema.h"
#include "filter_ema_priv.h"
#include "temsys_port.h"
#include <string.h>

#if TEMSYS_ENABLE_DYNAMIC_ALLOC
#include <stdlib.h>
#endif

static temsys_status_t filter_ema_validate_config(const filter_ema_config_t *config)
{
    if (config->mode == FILTER_EMA_INIT_ALPHA) {
        if (config->alpha_array != NULL) {
            for (size_t i = 0; i < config->dim; ++i) {
                const temsys_real_t a = config->alpha_array[i];
                if (!TEMSYS_ISFINITE(a) || a <= (temsys_real_t)0.0 || a > (temsys_real_t)1.0) {
                    return TEMSYS_ERR_INVALID_ARG;
                }
            }
        } else if (!TEMSYS_ISFINITE(config->alpha) ||
                   config->alpha <= (temsys_real_t)0.0 || config->alpha > (temsys_real_t)1.0) {
            return TEMSYS_ERR_INVALID_ARG;
        }
        return TEMSYS_OK;
    }

    if (config->mode == FILTER_EMA_INIT_WINDOW) {
        if (config->window_samples_array != NULL) {
            for (size_t i = 0; i < config->dim; ++i) {
                if (config->window_samples_array[i] < 1u) {
                    return TEMSYS_ERR_INVALID_ARG;
                }
            }
        } else if (config->window_samples < 1u) {
            return TEMSYS_ERR_INVALID_ARG;
        }
        return TEMSYS_OK;
    }

    return TEMSYS_ERR_INVALID_ARG;
}

static temsys_status_t filter_ema_setup_instance(struct filter_ema_t *filter,
                                              const filter_ema_config_t *config,
                                              temsys_real_t *buffer)
{
    const temsys_status_t valid = filter_ema_validate_config(config);
    if (valid != TEMSYS_OK) {
        return valid;
    }

    filter->dim = config->dim;
    filter->average = &buffer[0];
    filter->alpha = &buffer[config->dim];

    if (config->mode == FILTER_EMA_INIT_ALPHA) {
        for (size_t i = 0; i < config->dim; ++i) {
            filter->alpha[i] = (config->alpha_array != NULL) ? config->alpha_array[i] : config->alpha;
        }
    } else {
        for (size_t i = 0; i < config->dim; ++i) {
            const uint32_t n = (config->window_samples_array != NULL)
                               ? config->window_samples_array[i] : config->window_samples;
            /* Standard N-sample EMA equivalence: alpha = 2 / (N + 1) matches the
             * center-of-mass of an N-point simple moving average. */
            filter->alpha[i] = (temsys_real_t)2.0 / ((temsys_real_t)n + (temsys_real_t)1.0);
        }
    }

    memset(filter->average, 0, sizeof(temsys_real_t) * filter->dim);
    filter->fault_flags = TEMSYS_FAULT_NONE;
    filter->is_initialized = true;
    return TEMSYS_OK;
}

temsys_status_t filter_ema_init(filter_ema_storage_t *storage,
                             const filter_ema_config_t *config,
                             filter_ema_handle_t *ret_filter)
{
    if (storage == NULL || config == NULL || ret_filter == NULL ||
        config->dim == 0u || config->memory_buffer == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    memset(storage, 0, sizeof(*storage));
    struct filter_ema_t *filter = (struct filter_ema_t *)(void *)storage->bytes;
    filter->internal_buffer = NULL;
    filter->owns_struct = false;

    const temsys_status_t status = filter_ema_setup_instance(filter, config, config->memory_buffer);
    if (status != TEMSYS_OK) {
        memset(storage, 0, sizeof(*storage));
        return status;
    }

    *ret_filter = filter;
    return TEMSYS_OK;
}

temsys_status_t filter_ema_deinit(filter_ema_handle_t filter)
{
    if (filter == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!filter->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    filter->is_initialized = false;
    return TEMSYS_OK;
}

#if TEMSYS_ENABLE_DYNAMIC_ALLOC
temsys_status_t filter_ema_create(const filter_ema_config_t *config, filter_ema_handle_t *ret_filter)
{
    if (config == NULL || ret_filter == NULL || config->dim == 0u) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    struct filter_ema_t *filter = (struct filter_ema_t *)calloc(1u, sizeof(struct filter_ema_t));
    if (filter == NULL) {
        return TEMSYS_ERR_NO_MEM;
    }

    temsys_real_t *buffer = config->memory_buffer;
    if (buffer == NULL) {
        filter->internal_buffer = (temsys_real_t *)calloc(FILTER_EMA_BUFFER_SIZE(config->dim), sizeof(temsys_real_t));
        if (filter->internal_buffer == NULL) {
            free(filter);
            return TEMSYS_ERR_NO_MEM;
        }
        buffer = filter->internal_buffer;
    }

    filter->owns_struct = true;
    const temsys_status_t status = filter_ema_setup_instance(filter, config, buffer);
    if (status != TEMSYS_OK) {
        if (filter->internal_buffer != NULL) {
            free(filter->internal_buffer);
        }
        free(filter);
        return status;
    }

    *ret_filter = filter;
    return TEMSYS_OK;
}

temsys_status_t filter_ema_destroy(filter_ema_handle_t filter)
{
    if (filter == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!filter->owns_struct) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    if (filter->internal_buffer != NULL) {
        free(filter->internal_buffer);
        filter->internal_buffer = NULL;
    }
    filter->is_initialized = false;
    free(filter);
    return TEMSYS_OK;
}
#endif

temsys_status_t filter_ema_reset(filter_ema_handle_t filter)
{
    if (filter == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!filter->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    memset(filter->average, 0, sizeof(temsys_real_t) * filter->dim);
    filter->fault_flags = TEMSYS_FAULT_NONE;
    return TEMSYS_OK;
}

temsys_status_t filter_ema_set_state(filter_ema_handle_t filter, const temsys_real_t *initial_values)
{
    if (filter == NULL || initial_values == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!filter->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    for (size_t i = 0; i < filter->dim; ++i) {
        if (!TEMSYS_ISFINITE(initial_values[i])) {
            return TEMSYS_ERR_NON_FINITE;
        }
    }

    memcpy(filter->average, initial_values, sizeof(temsys_real_t) * filter->dim);
    return TEMSYS_OK;
}

temsys_status_t filter_ema_get_average(filter_ema_handle_t filter, temsys_real_t *out_averages)
{
    if (filter == NULL || out_averages == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!filter->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    memcpy(out_averages, filter->average, sizeof(temsys_real_t) * filter->dim);
    return TEMSYS_OK;
}

temsys_status_t filter_ema_get_fault_flags(filter_ema_handle_t filter, temsys_fault_flags_t *out_flags)
{
    if (filter == NULL || out_flags == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!filter->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    *out_flags = filter->fault_flags;
    return TEMSYS_OK;
}

temsys_status_t filter_ema_clear_fault_flags(filter_ema_handle_t filter)
{
    if (filter == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!filter->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    filter->fault_flags = TEMSYS_FAULT_NONE;
    return TEMSYS_OK;
}

temsys_status_t filter_ema_process(filter_ema_handle_t filter, const temsys_real_t *samples, temsys_real_t *out_averages)
{
    if (filter == NULL || samples == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!filter->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    const size_t dim = filter->dim;
    for (size_t i = 0; i < dim; ++i) {
        if (!TEMSYS_ISFINITE(samples[i])) {
            filter->fault_flags |= TEMSYS_FAULT_NON_FINITE_INPUT;
            temsys_port_notify_fault("filter_ema", filter->fault_flags);
            return TEMSYS_ERR_NON_FINITE;
        }
    }

    for (size_t i = 0; i < dim; ++i) {
        const temsys_real_t a = filter->alpha[i];
        const temsys_real_t avg = (a * samples[i]) + (((temsys_real_t)1.0 - a) * filter->average[i]);
        filter->average[i] = avg;

        if (out_averages != NULL) {
            out_averages[i] = avg;
        }
    }

    return TEMSYS_OK;
}

temsys_status_t filter_ema_process_scalar(filter_ema_handle_t filter, temsys_real_t sample, temsys_real_t *out_average)
{
    if (filter == NULL || filter->dim != 1u) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    return filter_ema_process(filter, &sample, out_average);
}
