# `ctrl_dtc`

Decoupled dead-time compensator implementing a Smith predictor with an optional first-order mismatch filter.

## Specifications

* **Storage:** `ctrl_dtc_storage_t` and `CTRL_DTC_BUFFER_SIZE(delay_steps)` elements of type `temsys_real_t`
* **Internal models:** `CTRL_DTC_MODEL_FIRST_ORDER` and `CTRL_DTC_MODEL_SECOND_ORDER`
* **Safety:** rejects non-finite inputs without altering model or delay line state when `TEMSYS_ENABLE_SAFETY_CHECKS` is enabled

## Core API

* `ctrl_dtc_init`, `ctrl_dtc_deinit`, `ctrl_dtc_reset`: lifecycle management
* `ctrl_dtc_compensate(dtc, measured_y, &out_compensated_y)`: compute delay-compensated feedback
* `ctrl_dtc_update_control(dtc, applied_u)`: advance the internal model and delay line using the applied actuator signal
* `ctrl_dtc_get_model_output(dtc, &out_model_y)`: read current undelayed model prediction
* `ctrl_dtc_get_fault_flags` and `ctrl_dtc_clear_fault_flags`: sticky fault bitmask access
