# `ctrl_ramp`

N-dimensional setpoint ramp limiter and trapezoidal profile generator.

## Specifications

* **Storage:** `ctrl_ramp_storage_t` and `CTRL_RAMP_BUFFER_SIZE(dim)` elements of type `temsys_real_t`
* **Modes:** asymmetric linear ramp when `max_accel_per_s2 <= 0`, or trapezoidal profile when `max_accel_per_s2 > 0`
* **Safety:** optional output bounds and non-finite input rejection

## Core API

* `ctrl_ramp_init`, `ctrl_ramp_deinit`, `ctrl_ramp_reset`: lifecycle management
* `ctrl_ramp_set_value`: preload channel positions and zero velocities
* `ctrl_ramp_process`: advance all channels toward targets
* `ctrl_ramp_process_scalar`: single-channel variant for `dim == 1`
* `ctrl_ramp_get_fault_flags` and `ctrl_ramp_clear_fault_flags`: sticky fault bitmask access
