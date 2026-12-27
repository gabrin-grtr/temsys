/**
 * @file sim_schedule.h
 * @brief Time-window scheduler for simulation events (disturbances, noise, faults).
 */

#pragma once

#include "temsys_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    SIM_SCHEDULE_ALWAYS = 0, /**< Active from t = 0 */
    SIM_SCHEDULE_ONCE,       /**< Active once in [start_s, start_s + duration_s) */
    SIM_SCHEDULE_PERIODIC    /**< Active for duration_s every period_s starting at start_s */
} sim_schedule_mode_t;

typedef struct {
    sim_schedule_mode_t mode;
    temsys_real_t start_s;      /**< Activation start time [s] (>= 0) */
    temsys_real_t duration_s;   /**< Active window [s] (<= 0 means unbounded for ALWAYS/ONCE) */
    temsys_real_t period_s;     /**< Repetition period [s] (> 0 for PERIODIC) */
} sim_schedule_t;

/**
 * @brief Return true if the schedule is active at time t_s.
 */
static inline bool sim_schedule_active(const sim_schedule_t *sched, temsys_real_t t_s)
{
    if (sched == NULL || t_s < sched->start_s) {
        return false;
    }

    const temsys_real_t elapsed = t_s - sched->start_s;

    if (sched->mode == SIM_SCHEDULE_ALWAYS) {
        return true;
    }

    if (sched->mode == SIM_SCHEDULE_ONCE) {
        if (sched->duration_s <= (temsys_real_t)0.0) {
            return true;
        }
        return elapsed < sched->duration_s;
    }

    if (sched->mode == SIM_SCHEDULE_PERIODIC) {
        if (sched->period_s <= (temsys_real_t)0.0 || sched->duration_s <= (temsys_real_t)0.0) {
            return false;
        }
        const temsys_real_t phase = elapsed - (sched->period_s * (temsys_real_t)((uint64_t)(elapsed / sched->period_s)));
        return phase < sched->duration_s;
    }

    return false;
}

#ifdef __cplusplus
}
#endif
