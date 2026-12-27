/**
 * @file sim_signal.c
 * @brief Signal generator implementation.
 */

#include "sim_signal.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

temsys_status_t sim_signal_validate(const sim_signal_config_t *config)
{
    if (config == NULL || !TEMSYS_ISFINITE(config->sample_period_s) ||
        config->sample_period_s <= (temsys_real_t)0.0) {
        return TEMSYS_ERR_INVALID_ARG;
    }
    if (!TEMSYS_ISFINITE(config->amplitude) || !TEMSYS_ISFINITE(config->offset) ||
        !TEMSYS_ISFINITE(config->start_s) || config->start_s < (temsys_real_t)0.0 ||
        !TEMSYS_ISFINITE(config->phase_rad)) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    if (config->type == SIM_SIGNAL_SINE) {
        if (!TEMSYS_ISFINITE(config->freq_hz) || config->freq_hz <= (temsys_real_t)0.0) {
            return TEMSYS_ERR_INVALID_ARG;
        }
    } else if (config->type == SIM_SIGNAL_CHIRP) {
        if (!TEMSYS_ISFINITE(config->freq_hz) || config->freq_hz <= (temsys_real_t)0.0 ||
            !TEMSYS_ISFINITE(config->end_freq_hz) || config->end_freq_hz <= (temsys_real_t)0.0 ||
            !TEMSYS_ISFINITE(config->duration_s) || config->duration_s <= (temsys_real_t)0.0) {
            return TEMSYS_ERR_INVALID_ARG;
        }
    } else if (config->type != SIM_SIGNAL_STEP && config->type != SIM_SIGNAL_RAMP) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    return TEMSYS_OK;
}

temsys_real_t sim_signal_sample(const sim_signal_config_t *config, size_t step_index)
{
    if (config == NULL) {
        return (temsys_real_t)0.0;
    }

    const temsys_real_t t = (temsys_real_t)step_index * config->sample_period_s;
    if (t < config->start_s) {
        return config->offset;
    }

    const temsys_real_t tau = t - config->start_s;

    switch (config->type) {
    case SIM_SIGNAL_STEP:
        return config->offset + config->amplitude;

    case SIM_SIGNAL_RAMP:
        return config->offset + (config->amplitude * tau);

    case SIM_SIGNAL_SINE: {
        const temsys_real_t angle = ((temsys_real_t)2.0 * (temsys_real_t)M_PI * config->freq_hz * tau) + config->phase_rad;
        return config->offset + (config->amplitude * TEMSYS_SIN(angle));
    }

    case SIM_SIGNAL_CHIRP: {
        const temsys_real_t t_eff = (tau < config->duration_s) ? tau : config->duration_s;
        const temsys_real_t k = (config->end_freq_hz - config->freq_hz) / config->duration_s;
        const temsys_real_t angle = (temsys_real_t)2.0 * (temsys_real_t)M_PI *
                                 ((config->freq_hz * t_eff) + ((temsys_real_t)0.5 * k * t_eff * t_eff)) +
                                 config->phase_rad;
        return config->offset + (config->amplitude * TEMSYS_SIN(angle));
    }

    default:
        return config->offset;
    }
}
