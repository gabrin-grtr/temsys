/**
 * @file filter_lpf.c
 * @brief N-dimensional first-order low-pass filter implementation.
 */

#include "filter_lpf.h"
#include "filter_lpf_priv.h"
#include "temsys_port.h"
#include <string.h>

#if TEMSYS_ENABLE_DYNAMIC_ALLOC
#include <stdlib.h>
#endif

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static temsys_status_t filter_lpf_validate_config(const filter_lpf_config_t *config)
{
    if (config->mode == FILTER_LPF_INIT_DIRECT) {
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

    if (config->mode == FILTER_LPF_INIT_CUTOFF) {
        if (!TEMSYS_ISFINITE(config->sample_period_s) || config->sample_period_s <= (temsys_real_t)0.0) {
            return TEMSYS_ERR_INVALID_ARG;
        }
        if (config->cutoff_freq_hz_array != NULL) {
            for (size_t i = 0; i < config->dim; ++i) {
                const temsys_real_t fc = config->cutoff_freq_hz_array[i];
                if (!TEMSYS_ISFINITE(fc) || fc <= (temsys_real_t)0.0) {
                    return TEMSYS_ERR_INVALID_ARG;
                }
                const temsys_real_t wc_ts = (temsys_real_t)2.0 * (temsys_real_t)M_PI * fc * config->sample_period_s;
                const temsys_real_t a = wc_ts / ((temsys_real_t)1.0 + wc_ts);
                if (!TEMSYS_ISFINITE(a) || a <= (temsys_real_t)0.0 || a > (temsys_real_t)1.0) {
                    return TEMSYS_ERR_INVALID_ARG;
                }
            }
        } else {
            if (!TEMSYS_ISFINITE(config->cutoff_freq_hz) || config->cutoff_freq_hz <= (temsys_real_t)0.0) {
                return TEMSYS_ERR_INVALID_ARG;
            }
            const temsys_real_t wc_ts = (temsys_real_t)2.0 * (temsys_real_t)M_PI * config->cutoff_freq_hz * config->sample_period_s;
            const temsys_real_t a = wc_ts / ((temsys_real_t)1.0 + wc_ts);
            if (!TEMSYS_ISFINITE(a) || a <= (temsys_real_t)0.0 || a > (temsys_real_t)1.0) {
                return TEMSYS_ERR_INVALID_ARG;
            }
        }
        return TEMSYS_OK;
    }

    return TEMSYS_ERR_INVALID_ARG;
}

static temsys_status_t filter_lpf_setup_instance(struct filter_lpf_t *filter,
                                              const filter_lpf_config_t *config,
                                              temsys_real_t *buffer)
{
    const temsys_status_t valid = filter_lpf_validate_config(config);
    if (valid != TEMSYS_OK) {
        return valid;
    }

    filter->dim = config->dim;
    filter->prev_output = &buffer[0];
    filter->alpha = &buffer[config->dim];

    if (config->mode == FILTER_LPF_INIT_DIRECT) {
        for (size_t i = 0; i < config->dim; ++i) {
            filter->alpha[i] = (config->alpha_array != NULL) ? config->alpha_array[i] : config->alpha;
        }
    } else {
        for (size_t i = 0; i < config->dim; ++i) {
            const temsys_real_t fc = (config->cutoff_freq_hz_array != NULL)
                                  ? config->cutoff_freq_hz_array[i] : config->cutoff_freq_hz;
            /* Backward-Euler discretization of H(s) = wc / (s + wc) guarantees alpha in (0, 1]
             * for all positive fc * dt without requiring expf() during initialization. */
            const temsys_real_t wc_ts = (temsys_real_t)2.0 * (temsys_real_t)M_PI * fc * config->sample_period_s;
            filter->alpha[i] = wc_ts / ((temsys_real_t)1.0 + wc_ts);
        }
    }

    memset(filter->prev_output, 0, sizeof(temsys_real_t) * filter->dim);
    filter->fault_flags = TEMSYS_FAULT_NONE;
    filter->is_initialized = true;
    return TEMSYS_OK;
}

temsys_status_t filter_lpf_init(filter_lpf_storage_t *storage,
                             const filter_lpf_config_t *config,
                             filter_lpf_handle_t *ret_filter)
{
    if (storage == NULL || config == NULL || ret_filter == NULL ||
        config->dim == 0u || config->memory_buffer == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    memset(storage, 0, sizeof(*storage));
    struct filter_lpf_t *filter = (struct filter_lpf_t *)(void *)storage->bytes;
    filter->internal_buffer = NULL;
    filter->owns_struct = false;

    const temsys_status_t status = filter_lpf_setup_instance(filter, config, config->memory_buffer);
    if (status != TEMSYS_OK) {
        memset(storage, 0, sizeof(*storage));
        return status;
    }

    *ret_filter = filter;
    return TEMSYS_OK;
}

temsys_status_t filter_lpf_deinit(filter_lpf_handle_t filter)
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
temsys_status_t filter_lpf_create(const filter_lpf_config_t *config, filter_lpf_handle_t *ret_filter)
{
    if (config == NULL || ret_filter == NULL || config->dim == 0u) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    struct filter_lpf_t *filter = (struct filter_lpf_t *)calloc(1u, sizeof(struct filter_lpf_t));
    if (filter == NULL) {
        return TEMSYS_ERR_NO_MEM;
    }

    temsys_real_t *buffer = config->memory_buffer;
    if (buffer == NULL) {
        filter->internal_buffer = (temsys_real_t *)calloc(FILTER_LPF_BUFFER_SIZE(config->dim), sizeof(temsys_real_t));
        if (filter->internal_buffer == NULL) {
            free(filter);
            return TEMSYS_ERR_NO_MEM;
        }
        buffer = filter->internal_buffer;
    }

    filter->owns_struct = true;
    const temsys_status_t status = filter_lpf_setup_instance(filter, config, buffer);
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

temsys_status_t filter_lpf_destroy(filter_lpf_handle_t filter)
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

temsys_status_t filter_lpf_reset(filter_lpf_handle_t filter)
{
    if (filter == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!filter->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    memset(filter->prev_output, 0, sizeof(temsys_real_t) * filter->dim);
    filter->fault_flags = TEMSYS_FAULT_NONE;
    return TEMSYS_OK;
}

temsys_status_t filter_lpf_set_state(filter_lpf_handle_t filter, const temsys_real_t *initial_values)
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

    memcpy(filter->prev_output, initial_values, sizeof(temsys_real_t) * filter->dim);
    return TEMSYS_OK;
}

temsys_status_t filter_lpf_get_output(filter_lpf_handle_t filter, temsys_real_t *out_values)
{
    if (filter == NULL || out_values == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!filter->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    memcpy(out_values, filter->prev_output, sizeof(temsys_real_t) * filter->dim);
    return TEMSYS_OK;
}

temsys_status_t filter_lpf_get_fault_flags(filter_lpf_handle_t filter, temsys_fault_flags_t *out_flags)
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

temsys_status_t filter_lpf_clear_fault_flags(filter_lpf_handle_t filter)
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

temsys_status_t filter_lpf_process(filter_lpf_handle_t filter, const temsys_real_t *input, temsys_real_t *out_filtered)
{
    if (filter == NULL || input == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!filter->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }

    const size_t dim = filter->dim;
    for (size_t i = 0; i < dim; ++i) {
        if (!TEMSYS_ISFINITE(input[i])) {
            filter->fault_flags |= TEMSYS_FAULT_NON_FINITE_INPUT;
            temsys_port_notify_fault("filter_lpf", filter->fault_flags);
            return TEMSYS_ERR_NON_FINITE;
        }
    }

    for (size_t i = 0; i < dim; ++i) {
        const temsys_real_t a = filter->alpha[i];
        const temsys_real_t y = (a * input[i]) + (((temsys_real_t)1.0 - a) * filter->prev_output[i]);
        filter->prev_output[i] = y;

        if (out_filtered != NULL) {
            out_filtered[i] = y;
        }
    }

    return TEMSYS_OK;
}

temsys_status_t filter_lpf_process_scalar(filter_lpf_handle_t filter, temsys_real_t input, temsys_real_t *out_filtered)
{
    if (filter == NULL || filter->dim != 1u) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    return filter_lpf_process(filter, &input, out_filtered);
}
