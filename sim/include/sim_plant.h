/**
 * @file sim_plant.h
 * @brief Dynamic plant simulator with transport delay and actuator nonlinearities.
 *
 * Processing pipeline per step:
 *   u -> clamp[u_min, u_max] -> deadzone -> +scheduled_disturbance -> delay_line -> plant_dynamics -> y_clean
 */

#pragma once

#include "sim_schedule.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    SIM_PLANT_FIRST_ORDER = 0, /**< G(s) = kp / (tau_p * s + 1) via exact ZOH */
    SIM_PLANT_SECOND_ORDER,    /**< G(s) = kp * wn^2 / (s^2 + 2*zeta*wn*s + wn^2) via RK4 */
    SIM_PLANT_INTEGRATOR,      /**< G(s) = gain / s via Euler integration */
    SIM_PLANT_DISCRETE_IIR     /**< H(z) = (b0 + b1*z^-1 + ...) / (1 + a1*z^-1 + ...) */
} sim_plant_type_t;

typedef struct {
    sim_plant_type_t type;
    temsys_real_t sample_period_s; /**< Sampling period [s] (> 0) */

    /* First-order, second-order, and integrator parameters */
    temsys_real_t gain;            /**< Static gain kp, or integrator gain Ki */
    temsys_real_t tau_s;           /**< First-order time constant [s] (> 0) */
    temsys_real_t natural_freq_rad_s; /**< Second-order natural frequency wn [rad/s] (> 0) */
    temsys_real_t damping_ratio;   /**< Second-order damping ratio zeta (>= 0) */

    /* Discrete IIR parameters: y[k] = sum(b[i]*u[k-i]) - sum(a[j]*y[k-j]), a[0] assumed 1.0 */
    const temsys_real_t *b_coeffs; /**< Numerator coefficients [b0 .. b_{num_b-1}] */
    size_t num_b;               /**< Numerator coefficient count (>= 1) */
    const temsys_real_t *a_coeffs; /**< Feedback coefficients a1..a_num_a, may be NULL if num_a is 0 */
    size_t num_a;                  /**< Feedback coefficient count */
    temsys_real_t *iir_state_buf;  /**< Caller buffer of num_b + num_a elements for IIR history */

    /* Actuator nonlinearities. Zero disables each limit. */
    temsys_real_t u_min;           /**< Lower actuator limit */
    temsys_real_t u_max;           /**< Upper actuator limit. Both bounds 0 leave input unbounded */
    temsys_real_t deadzone;        /**< Symmetric actuator deadzone half-width, non-negative */

    /* Transport delay. Zero disables. */
    size_t delay_samples;          /**< Pure delay in samples */
    temsys_real_t *delay_buffer;   /**< Caller buffer of delay_samples elements when delay_samples > 0 */

    /* External load disturbance added before plant dynamics */
    temsys_real_t disturbance;
    sim_schedule_t disturbance_schedule;
} sim_plant_config_t;

#define SIM_PLANT_DEFAULT_FOPDT(dt_s, kp_val, tau_val, d_samples, d_buf) \
    {                                                                    \
        .type = SIM_PLANT_FIRST_ORDER,                                   \
        .sample_period_s = (dt_s),                                       \
        .gain = (kp_val),                                                \
        .tau_s = (tau_val),                                              \
        .delay_samples = (d_samples),                                    \
        .delay_buffer = (d_buf)                                          \
    }

#define SIM_PLANT_DEFAULT_SOPDT(dt_s, kp_val, wn_rad_s, zeta_val) \
    {                                                             \
        .type = SIM_PLANT_SECOND_ORDER,                           \
        .sample_period_s = (dt_s),                                \
        .gain = (kp_val),                                         \
        .natural_freq_rad_s = (wn_rad_s),                         \
        .damping_ratio = (zeta_val)                               \
    }

/** @cond INTERNAL */
struct sim_plant_t {
    const temsys_real_t *b_coeffs;
    size_t num_b;
    const temsys_real_t *a_coeffs;
    size_t num_a;
    temsys_real_t *iir_u_hist;
    temsys_real_t *iir_y_hist;
    size_t delay_samples;
    temsys_real_t *delay_buffer;
    size_t delay_idx;
    size_t step_count;
    sim_schedule_t disturbance_schedule;
    temsys_real_t dt;
    temsys_real_t gain;
    temsys_real_t zoh_a;
    temsys_real_t zoh_b;
    temsys_real_t wn;
    temsys_real_t zeta;
    temsys_real_t u_min;
    temsys_real_t u_max;
    temsys_real_t deadzone;
    temsys_real_t disturbance;
    temsys_real_t state_y;
    temsys_real_t state_ydot;
    sim_plant_type_t type;
    bool has_limits;
    bool is_initialized;
};
/** @endcond */

typedef struct sim_plant_t sim_plant_storage_t;
typedef struct sim_plant_t *sim_plant_handle_t;
#define SIM_PLANT_STORAGE_BYTES sizeof(sim_plant_storage_t)

temsys_status_t sim_plant_init(sim_plant_storage_t *storage,
                            const sim_plant_config_t *config,
                            sim_plant_handle_t *ret_plant);

temsys_status_t sim_plant_reset(sim_plant_handle_t plant);

temsys_status_t sim_plant_set_disturbance(sim_plant_handle_t plant,
                                       temsys_real_t disturbance,
                                       sim_schedule_t schedule);

temsys_status_t sim_plant_step(sim_plant_handle_t plant,
                            temsys_real_t control_input,
                            temsys_real_t *out_y_clean);

temsys_status_t sim_plant_get_output(sim_plant_handle_t plant, temsys_real_t *out_y_clean);

#ifdef __cplusplus
}
#endif
