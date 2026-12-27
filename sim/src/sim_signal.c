/**
 * @file sim_signal.c
 * @brief Signal generator implementation.
 */

#include "sim_signal.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

csc_status_t sim_signal_validate(const sim_signal_config_t *config)
{
    if (config == NULL || !CSC_ISFINITE(config->sample_period_s) ||
        config->sample_period_s <= (csc_real_t)0.0) {
        return CSC_ERR_INVALID_ARG;
    }
    if (!CSC_ISFINITE(config->amplitude) || !CSC_ISFINITE(config->offset) ||
        !CSC_ISFINITE(config->start_s) || config->start_s < (csc_real_t)0.0 ||
        !CSC_ISFINITE(config->phase_rad)) {
        return CSC_ERR_INVALID_ARG;
    }

    if (config->type == SIM_SIGNAL_SINE) {
        if (!CSC_ISFINITE(config->freq_hz) || config->freq_hz <= (csc_real_t)0.0) {
            return CSC_ERR_INVALID_ARG;
        }
    } else if (config->type == SIM_SIGNAL_CHIRP) {
        if (!CSC_ISFINITE(config->freq_hz) || config->freq_hz <= (csc_real_t)0.0 ||
            !CSC_ISFINITE(config->end_freq_hz) || config->end_freq_hz <= (csc_real_t)0.0 ||
            !CSC_ISFINITE(config->duration_s) || config->duration_s <= (csc_real_t)0.0) {
            return CSC_ERR_INVALID_ARG;
        }
    } else if (config->type != SIM_SIGNAL_STEP && config->type != SIM_SIGNAL_RAMP) {
        return CSC_ERR_INVALID_ARG;
    }

    return CSC_OK;
}

csc_real_t sim_signal_sample(const sim_signal_config_t *config, size_t step_index)
{
    if (config == NULL) {
        return (csc_real_t)0.0;
    }

    const csc_real_t t = (csc_real_t)step_index * config->sample_period_s;
    if (t < config->start_s) {
        return config->offset;
    }

    const csc_real_t tau = t - config->start_s;

    switch (config->type) {
    case SIM_SIGNAL_STEP:
        return config->offset + config->amplitude;

    case SIM_SIGNAL_RAMP:
        return config->offset + (config->amplitude * tau);

    case SIM_SIGNAL_SINE: {
        const csc_real_t angle = ((csc_real_t)2.0 * (csc_real_t)M_PI * config->freq_hz * tau) + config->phase_rad;
        return config->offset + (config->amplitude * CSC_SIN(angle));
    }

    case SIM_SIGNAL_CHIRP: {
        const csc_real_t t_eff = (tau < config->duration_s) ? tau : config->duration_s;
        const csc_real_t k = (config->end_freq_hz - config->freq_hz) / config->duration_s;
        const csc_real_t angle = (csc_real_t)2.0 * (csc_real_t)M_PI *
                                 ((config->freq_hz * t_eff) + ((csc_real_t)0.5 * k * t_eff * t_eff)) +
                                 config->phase_rad;
        return config->offset + (config->amplitude * CSC_SIN(angle));
    }

    default:
        return config->offset;
    }
}
