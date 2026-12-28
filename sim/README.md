# `sim`

## Summary

Host-only simulation suite for closed-loop validation, fault injection, metrics evaluation, and external host bridging.

## Storage

Each simulator component uses its own storage struct (`sim_plant_storage_t`, `sim_sensor_storage_t`, `sim_metrics_storage_t`) and caller buffers for transport delays or IIR state.

## Parameters

Unit symbols follow [Units and Conventions](../docs/user/units.md).

| Component | Key Fields | Unit |
| :--- | :--- | :--- |
| `sim_plant` | `sample_period_s`, `tau_s` | s |
| `sim_plant` | `natural_freq_rad_s` | rad/s |
| `sim_plant` | `gain`, `damping_ratio` | meas/ctrl, dimensionless |
| `sim_plant` | `u_min`, `u_max`, `deadzone` | ctrl |
| `sim_plant` | `delay_samples` | samples |
| `sim_sensor` | `sample_period_s`, `drift_per_s` | s, meas/s |
| `sim_sensor` | `bias`, `noise_std`, `quantization_step`, `outlier_magnitude` | meas |
| `sim_signal` | `sample_period_s`, `start_s`, `duration_s` | s |
| `sim_signal` | `freq_hz`, `end_freq_hz`, `phase_rad` | Hz, Hz, rad |
| `sim_signal` | `amplitude`, `offset` | sig (ramp slope: sig/s) |
| `sim_rls` | `forgetting_factor`, `initial_cov` | dimensionless, meas² |

## Constraints

* Targets host environments only and is excluded from ESP-IDF builds.
* Built only when `TEMSYS_BUILD_SIM` is `ON`.

## Core Functions

* Scheduler: `sim_schedule_active`
* Signals: `sim_signal_sample`
* Plant: `sim_plant_init`, `sim_plant_reset`, `sim_plant_set_disturbance`, `sim_plant_step`, `sim_plant_get_output`
* Sensor: `sim_sensor_init`, `sim_sensor_reset`, `sim_sensor_apply`
* Metrics: `sim_metrics_init`, `sim_metrics_reset`, `sim_metrics_update`, `sim_metrics_get_report`
* Identification: `sim_rls_init`, `sim_rls_update`, `sim_rls_get_params`
* Bridge: `sim_bridge_abi_version`

## Minimal Example

See [Simulation Guide](../docs/user/simulation.md) and `sim/test/test_sim_host.c`.
