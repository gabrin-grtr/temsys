# `ctrl_onoff`

N-dimensional hysteresis controller with minimum active and inactive dwell timers and safe-state support.

## Specifications

* **Storage:** `ctrl_onoff_storage_t` and `CTRL_ONOFF_BUFFER_SIZE(dim)` elements of type `temsys_real_t`
* **Dwell timers:** enforce `min_on_time_s` and `min_off_time_s` before state transitions
* **Safety:** supports measurement bounds, non-finite rejection, and safe-state latching

## Core API

* `ctrl_onoff_init`, `ctrl_onoff_deinit`, `ctrl_onoff_reset`: lifecycle management
* `ctrl_onoff_process`: compute outputs for all channels
* `ctrl_onoff_process_scalar`: single-channel variant for `dim == 1`
* `ctrl_onoff_enter_safe_state` and `ctrl_onoff_clear_safe_state`: control safe-state latching
* `ctrl_onoff_get_fault_flags` and `ctrl_onoff_clear_fault_flags`: sticky fault bitmask access
