# `sim`

## Summary

Host-only simulation suite for closed-loop validation, fault injection, metrics evaluation, and external host bridging.

## Storage

Each simulator component uses its own opaque caller-allocated storage struct (`sim_plant_storage_t`, `sim_sensor_storage_t`, `sim_metrics_storage_t`) plus caller buffers for transport delays or IIR state.

## Parameters

See Doxygen output generated from `sim/include/` for per-component configuration structs.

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
