# `sim`

## Summary

Simulation suite for closed-loop validation, fault injection, metrics evaluation, and external host bridging.

## Storage

Each simulator component uses caller-owned storage (`sim_plant_storage_t`, `sim_sensor_storage_t`, `sim_metrics_storage_t`, and `sim_rls_t`) plus caller buffers for transport delays or IIR state.

## Parameters

Unit symbols follow [Units and Conventions](../docs/user/units.md).

### `sim_schedule`

| Field | Unit | Domain | Default |
| :--- | :--- | :--- | :--- |
| `mode` | — | `ALWAYS`, `ONCE`, or `PERIODIC` | `SIM_SCHEDULE_ALWAYS` |
| `start_s` | s | `>= 0` | `0` |
| `duration_s` | s | `<= 0` unbounded for `ALWAYS`/`ONCE` | `0` |
| `period_s` | s | `> 0` for `PERIODIC` | `0` |

### `sim_signal`

| Field | Unit | Domain | Default |
| :--- | :--- | :--- | :--- |
| `type` | — | `STEP`, `RAMP`, `SINE`, or `CHIRP` | `SIM_SIGNAL_STEP` |
| `sample_period_s` | s | `> 0` | required |
| `amplitude` | sig | finite; slope in `sig/s` for `RAMP` | required |
| `offset` | sig | finite | `0` |
| `start_s` | s | `>= 0` | `0` |
| `freq_hz`, `end_freq_hz` | Hz | `>= 0` | `0` |
| `duration_s` | s | `>= 0` for `CHIRP` | `0` |
| `phase_rad` | rad | finite | `0` |

### `sim_plant`

| Field | Unit | Domain | Default |
| :--- | :--- | :--- | :--- |
| `type` | — | `FIRST_ORDER`, `SECOND_ORDER`, `INTEGRATOR`, or `DISCRETE_IIR` | required |
| `sample_period_s` | s | `> 0` | required |
| `gain` | meas/ctrl | finite | required |
| `tau_s` | s | `> 0` for `FIRST_ORDER` | required for `FIRST_ORDER` |
| `natural_freq_rad_s` | rad/s | `> 0` for `SECOND_ORDER` | required for `SECOND_ORDER` |
| `damping_ratio` | dimensionless | `>= 0` | `0` |
| `u_min`, `u_max` | ctrl | `max > min` or both `0` | unbounded |
| `deadzone` | ctrl | `>= 0` | `0` |
| `delay_samples` | samples | `>= 0` | `0` |

### `sim_sensor`

| Field | Unit | Domain | Default |
| :--- | :--- | :--- | :--- |
| `sample_period_s` | s | `> 0` | required |
| `bias` | meas | finite | `0` |
| `drift_per_s` | meas/s | finite | `0` |
| `noise_std` | meas | `>= 0` | `0` |
| `quantization_step` | meas | `>= 0` | `0` disables |
| `outlier_magnitude` | meas | finite | `0` |
| `dropout_burst_min`, `dropout_burst_max` | samples | `min <= max` when `max > 0` | `0` selects single sample |
| `latency_samples` | samples | `>= 0` | `0` disables |

### `sim_metrics`

| Field | Unit | Domain | Default |
| :--- | :--- | :--- | :--- |
| `sample_period_s` | s | `> 0` | required |
| `initial_value`, `target_value` | meas | finite | `0` |
| `settling_band_ratio` | dimensionless | `<= 0` selects `0.02` | `0.02` |

### `sim_rls`

| Field | Unit | Domain | Default |
| :--- | :--- | :--- | :--- |
| `forgetting_factor` | dimensionless | `(0, 1]` | required |
| `initial_cov` | meas² | `> 0` | required |

### `sim_interface`

| Field | Unit | Domain | Default |
| :--- | :--- | :--- | :--- |
| `sample_period_s` | s | `> 0` | required |
| `num_steps` | samples | `> 0` | required |
| `dt_jitter_ratio` | dimensionless | `[0, 0.5)` | `0` disables |
| `meas_var` | meas² | `>= 0` | `0` selects `0.05` |

## Constraints

* Targets host environments only and is excluded from ESP-IDF builds.
* Built only when `TEMSYS_BUILD_SIM` is `ON`.

## Core Functions

* Scheduler: `sim_schedule_active`
* Signals: `sim_signal_sample`
* Plant: `sim_plant_init`, `sim_plant_reset`, `sim_plant_set_disturbance`, `sim_plant_step`, `sim_plant_get_output`
* Sensor: `sim_sensor_init`, `sim_sensor_reset`, `sim_sensor_apply`
* Metrics: `sim_metrics_init`, `sim_metrics_reset`, `sim_metrics_update`, `sim_metrics_get_report`, `sim_csv_write_header`, `sim_csv_write_row`, `sim_metrics_write_json`
* Runner: `sim_run_closed_loop`
* Identification: `sim_rls_init`, `sim_rls_update`, `sim_rls_get_params`
* Bridge: `sim_bridge_abi_version`

## Minimal Example

See [Simulation Guide](../docs/user/simulation.md) and `sim/test/test_sim.c`.
