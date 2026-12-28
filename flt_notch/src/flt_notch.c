/**
 * @file flt_notch.c
 * @brief Biquad notch filter implementation.
 */

#include "flt_notch.h"
#include "flt_notch_priv.h"
#include "temsys_port.h"
#include <string.h>

#if TEMSYS_ENABLE_DYNAMIC_ALLOC
#include <stdlib.h>
#endif

static void flt_notch_compute_coeffs(struct flt_notch_t *dev,
                                     temsys_real_t center_freq_hz,
                                     temsys_real_t q_factor)
{
    const temsys_real_t w0 = TEMSYS_TWO_PI * (center_freq_hz / dev->sample_rate_hz);
    const temsys_real_t cos_w0 = TEMSYS_COS(w0);
    const temsys_real_t alpha = TEMSYS_SIN(w0) / ((temsys_real_t)2.0 * q_factor);
    const temsys_real_t inv_a0 = (temsys_real_t)1.0 / ((temsys_real_t)1.0 + alpha);

    dev->b0 = inv_a0;
    dev->b1 = ((temsys_real_t)-2.0 * cos_w0) * inv_a0;
    dev->b2 = inv_a0;
    dev->a1 = dev->b1;
    dev->a2 = ((temsys_real_t)1.0 - alpha) * inv_a0;
}

static temsys_status_t flt_notch_setup(struct flt_notch_t *dev,
                                       const flt_notch_config_t *config,
                                       temsys_real_t *buffer)
{
    if (!TEMSYS_ISFINITE(config->sample_rate_hz) || config->sample_rate_hz <= (temsys_real_t)0.0 ||
        !TEMSYS_ISFINITE(config->center_freq_hz) || config->center_freq_hz <= (temsys_real_t)0.0 ||
        config->center_freq_hz >= (config->sample_rate_hz * (temsys_real_t)0.5) ||
        !TEMSYS_ISFINITE(config->q_factor) || config->q_factor <= (temsys_real_t)0.0) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    dev->dim = config->dim;
    dev->sample_rate_hz = config->sample_rate_hz;
    dev->state = buffer;
    memset(dev->state, 0, sizeof(temsys_real_t) * dev->dim * 2u);
    flt_notch_compute_coeffs(dev, config->center_freq_hz, config->q_factor);
    dev->fault_flags = TEMSYS_FAULT_NONE;
    dev->is_initialized = true;
    return TEMSYS_OK;
}

temsys_status_t flt_notch_init(flt_notch_storage_t *storage,
                               const flt_notch_config_t *config,
                               flt_notch_handle_t *ret_flt)
{
    if (storage == NULL || config == NULL || ret_flt == NULL ||
        config->dim == 0u || config->memory_buffer == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    memset(storage, 0, sizeof(*storage));
    struct flt_notch_t *dev = (struct flt_notch_t *)(void *)storage->bytes;
    dev->internal_buffer = NULL;
    dev->owns_struct = false;

    const temsys_status_t status = flt_notch_setup(dev, config, config->memory_buffer);
    if (status != TEMSYS_OK) {
        memset(storage, 0, sizeof(*storage));
        return status;
    }

    *ret_flt = dev;
    return TEMSYS_OK;
}

temsys_status_t flt_notch_deinit(flt_notch_handle_t flt)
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
temsys_status_t flt_notch_create(const flt_notch_config_t *config, flt_notch_handle_t *ret_flt)
{
    if (config == NULL || ret_flt == NULL || config->dim == 0u) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    struct flt_notch_t *dev = (struct flt_notch_t *)calloc(1u, sizeof(struct flt_notch_t));
    if (dev == NULL) {
        return TEMSYS_ERR_NO_MEM;
    }

    temsys_real_t *buffer = config->memory_buffer;
    if (buffer == NULL) {
        dev->internal_buffer = (temsys_real_t *)calloc(FLT_NOTCH_BUFFER_SIZE(config->dim), sizeof(temsys_real_t));
        if (dev->internal_buffer == NULL) {
            free(dev);
            return TEMSYS_ERR_NO_MEM;
        }
        buffer = dev->internal_buffer;
    }

    dev->owns_struct = true;
    const temsys_status_t status = flt_notch_setup(dev, config, buffer);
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

temsys_status_t flt_notch_destroy(flt_notch_handle_t flt)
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

temsys_status_t flt_notch_reset(flt_notch_handle_t flt)
{
    if (flt == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!flt->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    memset(flt->state, 0, sizeof(temsys_real_t) * flt->dim * 2u);
    flt->fault_flags = TEMSYS_FAULT_NONE;
    return TEMSYS_OK;
}

temsys_status_t flt_notch_set_frequency(flt_notch_handle_t flt,
                                        temsys_real_t center_freq_hz,
                                        temsys_real_t q_factor)
{
    if (flt == NULL || !TEMSYS_ISFINITE(center_freq_hz) || center_freq_hz <= (temsys_real_t)0.0 ||
        !TEMSYS_ISFINITE(q_factor) || q_factor <= (temsys_real_t)0.0) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!flt->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    if (center_freq_hz >= (flt->sample_rate_hz * (temsys_real_t)0.5)) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    flt_notch_compute_coeffs(flt, center_freq_hz, q_factor);
    return TEMSYS_OK;
}

temsys_status_t flt_notch_get_fault_flags(flt_notch_handle_t flt, temsys_fault_flags_t *out_flags)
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

temsys_status_t flt_notch_clear_fault_flags(flt_notch_handle_t flt)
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

temsys_status_t flt_notch_process(flt_notch_handle_t flt,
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
            temsys_port_notify_fault("flt_notch", flt->fault_flags);
            return TEMSYS_ERR_NON_FINITE;
        }
    }
#endif

    for (size_t ch = 0u; ch < flt->dim; ++ch) {
        const temsys_real_t x = inputs[ch];
        temsys_real_t *st = &flt->state[ch * 2u];
        const temsys_real_t y = (flt->b0 * x) + st[0];
        st[0] = (flt->b1 * x) - (flt->a1 * y) + st[1];
        st[1] = (flt->b2 * x) - (flt->a2 * y);
        outputs[ch] = y;
    }
    return TEMSYS_OK;
}

temsys_status_t flt_notch_process_scalar(flt_notch_handle_t flt,
                                         temsys_real_t input,
                                         temsys_real_t *output)
{
    if (flt == NULL || flt->dim != 1u) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    return flt_notch_process(flt, &input, output);
}
