/**
 * @file sim_runner.c
 * @brief Closed-loop SIL runner supporting timing jitter and external blocks.
 */

#include "sim_interface.h"

static uint32_t runner_xorshift32(uint32_t *state)
{
    uint32_t x = *state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *state = x;
    return x;
}

static temsys_real_t runner_uniform_pm1(uint32_t *state)
{
    const uint32_t r = runner_xorshift32(state);
    const temsys_real_t u01 = (temsys_real_t)(r >> 8) / (temsys_real_t)16777215.0;
    return ((temsys_real_t)2.0 * u01) - (temsys_real_t)1.0;
}

static bool runner_args_valid(sim_plant_handle_t plant,
                              sim_sensor_handle_t sensor,
                              const sim_signal_config_t *ref_cfg,
                              const sim_controller_if_t *controller,
                              const sim_estimator_if_t *estimator,
                              sim_metrics_handle_t metrics,
                              const sim_loop_config_t *loop_cfg)
{
    if (plant == NULL || sensor == NULL || ref_cfg == NULL ||
        controller == NULL || controller->step == NULL ||
        metrics == NULL || loop_cfg == NULL || loop_cfg->num_steps == 0u) {
        return false;
    }
    if (!TEMSYS_ISFINITE(loop_cfg->sample_period_s) || loop_cfg->sample_period_s <= (temsys_real_t)0.0 ||
        !TEMSYS_ISFINITE(loop_cfg->dt_jitter_ratio) ||
        loop_cfg->dt_jitter_ratio < (temsys_real_t)0.0 ||
        loop_cfg->dt_jitter_ratio >= (temsys_real_t)0.5 ||
        !TEMSYS_ISFINITE(loop_cfg->meas_var) || loop_cfg->meas_var < (temsys_real_t)0.0) {
        return false;
    }
    if (estimator != NULL &&
        (estimator->predict == NULL || estimator->update == NULL || estimator->get_state == NULL)) {
        return false;
    }
    return true;
}

static temsys_status_t runner_reset_blocks(sim_plant_handle_t plant,
                                           sim_sensor_handle_t sensor,
                                           const sim_controller_if_t *controller,
                                           const sim_estimator_if_t *estimator,
                                           sim_metrics_handle_t metrics,
                                           FILE *csv_out)
{
    temsys_status_t st = sim_plant_reset(plant);
    if (st == TEMSYS_OK) {
        st = sim_sensor_reset(sensor);
    }
    if (st == TEMSYS_OK) {
        st = sim_metrics_reset(metrics);
    }
    if (st == TEMSYS_OK && controller->reset != NULL) {
        st = controller->reset(controller->ctx);
    }
    if (st == TEMSYS_OK && estimator != NULL && estimator->reset != NULL) {
        st = estimator->reset(estimator->ctx);
    }
    if (st == TEMSYS_OK && csv_out != NULL) {
        st = sim_csv_write_header(csv_out);
    }
    return st;
}

static temsys_status_t runner_step_estimator(const sim_estimator_if_t *estimator,
                                             temsys_real_t dt_eff,
                                             temsys_real_t y_meas,
                                             temsys_real_t meas_var,
                                             temsys_real_t *out_est)
{
    temsys_status_t st = estimator->predict(estimator->ctx, dt_eff);
    if (st != TEMSYS_OK) {
        return st;
    }
    if (TEMSYS_ISFINITE(y_meas)) {
        const temsys_real_t r_var = (meas_var > (temsys_real_t)0.0) ? meas_var : (temsys_real_t)0.05;
        const temsys_status_t ust = estimator->update(estimator->ctx, y_meas, r_var);
        if (ust != TEMSYS_OK && ust != TEMSYS_ERR_FAULT_ACTIVE && ust != TEMSYS_ERR_NON_FINITE) {
            return ust;
        }
    }
    temsys_real_t state_buf[3] = { 0 };
    st = estimator->get_state(estimator->ctx, state_buf, 3u);
    if (st == TEMSYS_OK) {
        *out_est = state_buf[0];
    }
    return st;
}

temsys_status_t sim_run_closed_loop(sim_plant_handle_t plant,
                                    sim_sensor_handle_t sensor,
                                    const sim_signal_config_t *ref_cfg,
                                    const sim_controller_if_t *controller,
                                    const sim_estimator_if_t *estimator,
                                    sim_metrics_handle_t metrics,
                                    const sim_loop_config_t *loop_cfg)
{
    if (!runner_args_valid(plant, sensor, ref_cfg, controller, estimator, metrics, loop_cfg)) {
        return TEMSYS_ERR_INVALID_ARG;
    }

    temsys_status_t st = runner_reset_blocks(plant, sensor, controller, estimator, metrics, loop_cfg->csv_out);
    if (st != TEMSYS_OK) {
        return st;
    }

    uint32_t rng = (loop_cfg->jitter_seed == 0u) ? 0xA341316Cu : loop_cfg->jitter_seed;
    temsys_real_t y_clean = (temsys_real_t)0.0;
    temsys_real_t u = (temsys_real_t)0.0;
    temsys_real_t t_s = (temsys_real_t)0.0;

    for (size_t k = 0u; k < loop_cfg->num_steps; ++k) {
        temsys_real_t dt_eff = loop_cfg->sample_period_s;
        if (loop_cfg->dt_jitter_ratio > (temsys_real_t)0.0) {
            dt_eff *= (temsys_real_t)1.0 + (loop_cfg->dt_jitter_ratio * runner_uniform_pm1(&rng));
        }

        const temsys_real_t ref = sim_signal_sample(ref_cfg, k);
        temsys_real_t y_meas = (temsys_real_t)0.0;
        st = sim_sensor_apply(sensor, y_clean, &y_meas);
        if (st != TEMSYS_OK) {
            return st;
        }

        temsys_real_t y_fb = y_meas;
        temsys_real_t y_eval = y_clean;
        if (estimator != NULL) {
            st = runner_step_estimator(estimator, dt_eff, y_meas, loop_cfg->meas_var, &y_fb);
            if (st != TEMSYS_OK) {
                return st;
            }
            y_eval = y_fb;
        }

        const temsys_status_t cst = controller->step(controller->ctx, ref, y_fb, dt_eff, &u);
        if (cst != TEMSYS_OK && cst != TEMSYS_ERR_FAULT_ACTIVE && cst != TEMSYS_ERR_NON_FINITE) {
            return cst;
        }

        st = sim_plant_step(plant, u, &y_clean);
        if (st == TEMSYS_OK) {
            st = sim_metrics_update(metrics, ref, y_clean, y_meas, y_eval, u);
        }
        if (st == TEMSYS_OK && loop_cfg->csv_out != NULL) {
            st = sim_csv_write_row(loop_cfg->csv_out, t_s, ref, y_clean, y_meas, u);
        }
        if (st != TEMSYS_OK) {
            return st;
        }

        t_s += dt_eff;
    }

    return TEMSYS_OK;
}
