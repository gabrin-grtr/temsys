/**
 * @file sim_signal.h
 * @brief Deterministic reference and excitation signal generator.
 */

#pragma once

#include "temsys_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    SIM_SIGNAL_STEP = 0, /**< Step from initial_value to initial_value + amplitude at start_s */
    SIM_SIGNAL_RAMP,     /**< Linear ramp with slope = amplitude [units/s] starting at start_s */
    SIM_SIGNAL_SINE,     /**< Sinusoid: offset + amplitude * sin(2 * pi * freq_hz * t + phase_rad) */
    SIM_SIGNAL_CHIRP     /**< Linear frequency sweep from freq_hz to end_freq_hz over duration_s */
} sim_signal_type_t;

typedef struct {
    sim_signal_type_t type;
    temsys_real_t sample_period_s; /**< Sampling period [s] (> 0) */
    temsys_real_t amplitude;       /**< Step height, ramp slope [units/s], or wave amplitude */
    temsys_real_t offset;          /**< Initial / DC offset */
    temsys_real_t start_s;         /**< Start time [s] (>= 0) */
    temsys_real_t freq_hz;         /**< Base or start frequency [Hz] (> 0 for SINE/CHIRP) */
    temsys_real_t end_freq_hz;     /**< End frequency [Hz] (> 0 for CHIRP) */
    temsys_real_t duration_s;      /**< Sweep duration [s] (> 0 for CHIRP) */
    temsys_real_t phase_rad;       /**< Initial phase [rad] */
} sim_signal_config_t;

#define SIM_SIGNAL_DEFAULT_STEP(dt_s, step_amp) \
    {                                           \
        .type = SIM_SIGNAL_STEP,                \
        .sample_period_s = (dt_s),              \
        .amplitude = (step_amp)                 \
    }

#define SIM_SIGNAL_DEFAULT_SINE(dt_s, amp, f_hz) \
    {                                            \
        .type = SIM_SIGNAL_SINE,                 \
        .sample_period_s = (dt_s),               \
        .amplitude = (amp),                      \
        .freq_hz = (f_hz)                        \
    }

temsys_status_t sim_signal_validate(const sim_signal_config_t *config);
temsys_real_t sim_signal_sample(const sim_signal_config_t *config, size_t step_index);

#ifdef __cplusplus
}
#endif
