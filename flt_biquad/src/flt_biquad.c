/**
 * @file flt_biquad.c
 * @brief Cascaded second-order sections IIR filter implementation.
 */

#include "flt_biquad.h"
#include "temsys_port.h"
#include <string.h>

#if TEMSYS_ENABLE_DYNAMIC_ALLOC
#include <stdlib.h>
#endif

static temsys_status_t flt_biquad_setup(struct flt_biquad_t *dev,
                                        const flt_biquad_config_t *config,
                                        temsys_real_t *buffer)
{
    if (config->sections == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    dev->dim = config->dim;
    dev->num_sections = config->num_sections;
    dev->coeffs = &buffer[0];
    dev->state = &buffer[config->num_sections * 5u];

    bool all_fo = true;
    for (size_t s = 0u; s < config->num_sections; ++s) {
        const flt_biquad_section_t *sec = &config->sections[s];
        if (!TEMSYS_ISFINITE(sec->b0) || !TEMSYS_ISFINITE(sec->b1) ||
            !TEMSYS_ISFINITE(sec->b2) || !TEMSYS_ISFINITE(sec->a1) ||
            !TEMSYS_ISFINITE(sec->a2) ||
            TEMSYS_FABS(sec->a2) >= (temsys_real_t)1.0 ||
            TEMSYS_FABS(sec->a1) >= ((temsys_real_t)1.0 + sec->a2)) {
            return TEMSYS_ERR_INVALID_ARG;
        }
        if (sec->b2 != (temsys_real_t)0.0 || sec->a2 != (temsys_real_t)0.0) {
            all_fo = false;
        }
        temsys_real_t *c = &dev->coeffs[s * 5u];
        c[0] = sec->b0;
        c[1] = sec->b1;
        c[2] = sec->b2;
        c[3] = sec->a1;
        c[4] = sec->a2;
    }

    memset(dev->state, 0, sizeof(temsys_real_t) * dev->dim * dev->num_sections * 2u);
    dev->all_first_order = all_fo;
    dev->fault_flags = TEMSYS_FAULT_NONE;
    dev->is_initialized = true;
    return TEMSYS_OK;
}

temsys_status_t flt_biquad_init(flt_biquad_storage_t *storage,
                                const flt_biquad_config_t *config,
                                flt_biquad_handle_t *ret_flt)
{
    if (storage == NULL || config == NULL || ret_flt == NULL ||
        config->dim == 0u || config->num_sections == 0u ||
        config->sections == NULL || config->memory_buffer == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    memset(storage, 0, sizeof(*storage));
    struct flt_biquad_t *dev = storage;
    dev->internal_buffer = NULL;
    dev->owns_struct = false;

    const temsys_status_t status = flt_biquad_setup(dev, config, config->memory_buffer);
    if (status != TEMSYS_OK) {
        memset(storage, 0, sizeof(*storage));
        return status;
    }

    *ret_flt = dev;
    return TEMSYS_OK;
}

temsys_status_t flt_biquad_deinit(flt_biquad_handle_t flt)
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
temsys_status_t flt_biquad_create(const flt_biquad_config_t *config, flt_biquad_handle_t *ret_flt)
{
    if (config == NULL || ret_flt == NULL || config->dim == 0u ||
        config->num_sections == 0u || config->sections == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    struct flt_biquad_t *dev = (struct flt_biquad_t *)calloc(1u, sizeof(struct flt_biquad_t));
    if (dev == NULL) {
        return TEMSYS_ERR_NO_MEM;
    }

    temsys_real_t *buffer = config->memory_buffer;
    if (buffer == NULL) {
        dev->internal_buffer = (temsys_real_t *)calloc(FLT_BIQUAD_BUFFER_SIZE(config->dim, config->num_sections),
                                                       sizeof(temsys_real_t));
        if (dev->internal_buffer == NULL) {
            free(dev);
            return TEMSYS_ERR_NO_MEM;
        }
        buffer = dev->internal_buffer;
    }

    dev->owns_struct = true;
    const temsys_status_t status = flt_biquad_setup(dev, config, buffer);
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

temsys_status_t flt_biquad_destroy(flt_biquad_handle_t flt)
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

temsys_status_t flt_biquad_reset(flt_biquad_handle_t flt)
{
    if (flt == NULL) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!flt->is_initialized) {
        return TEMSYS_ERR_INVALID_STATE;
    }
    memset(flt->state, 0, sizeof(temsys_real_t) * flt->dim * flt->num_sections * 2u);
    flt->fault_flags = TEMSYS_FAULT_NONE;
    return TEMSYS_OK;
}

temsys_status_t flt_biquad_get_fault_flags(flt_biquad_handle_t flt, temsys_fault_flags_t *out_flags)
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

temsys_status_t flt_biquad_clear_fault_flags(flt_biquad_handle_t flt)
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

temsys_status_t flt_biquad_process(flt_biquad_handle_t flt,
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
            temsys_port_notify_fault("flt_biquad", flt->fault_flags);
            return TEMSYS_ERR_NON_FINITE;
        }
    }
#endif

    const size_t nsec = flt->num_sections;
    if (flt->all_first_order) {
        for (size_t ch = 0u; ch < flt->dim; ++ch) {
            temsys_real_t x = inputs[ch];
            for (size_t s = 0u; s < nsec; ++s) {
                const temsys_real_t *c = &flt->coeffs[s * 5u];
                temsys_real_t *st = &flt->state[((ch * nsec) + s) * 2u];
                const temsys_real_t y = (c[0] * x) + st[0];
                st[0] = (c[1] * x) - (c[3] * y);
                x = y;
            }
            outputs[ch] = x;
        }
    } else {
        for (size_t ch = 0u; ch < flt->dim; ++ch) {
            temsys_real_t x = inputs[ch];
            for (size_t s = 0u; s < nsec; ++s) {
                const temsys_real_t *c = &flt->coeffs[s * 5u];
                temsys_real_t *st = &flt->state[((ch * nsec) + s) * 2u];
                const temsys_real_t y = (c[0] * x) + st[0];
                st[0] = (c[1] * x) - (c[3] * y) + st[1];
                st[1] = (c[2] * x) - (c[4] * y);
                x = y;
            }
            outputs[ch] = x;
        }
    }

    return TEMSYS_OK;
}

temsys_status_t flt_biquad_process_scalar(flt_biquad_handle_t flt,
                                          temsys_real_t input,
                                          temsys_real_t *output)
{
    if (flt == NULL || flt->dim != 1u) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    return flt_biquad_process(flt, &input, output);
}
