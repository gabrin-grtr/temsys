# `ctrl_leadlag`

N-dimensional lead-lag compensator discretized with Tustin.

## Mathematical Model

$$
C(s) = K \frac{\tau_z s + 1}{\tau_p s + 1}
$$

## Specifications

* **Storage:** `ctrl_leadlag_storage_t` and `CTRL_LEADLAG_BUFFER_SIZE(dim)` elements of type `temsys_real_t`
* **Safety:** optional output saturation and non-finite input rejection

## Core API

* `ctrl_leadlag_init`, `ctrl_leadlag_deinit`, `ctrl_leadlag_reset`: lifecycle management
* `ctrl_leadlag_process`: compute outputs for all channels
* `ctrl_leadlag_process_scalar`: single-channel variant for `dim == 1`
* `ctrl_leadlag_get_fault_flags` and `ctrl_leadlag_clear_fault_flags`: sticky fault bitmask access
