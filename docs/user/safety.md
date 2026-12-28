# Safety

Controllers and signal processors include optional runtime safeguards enabled by default via `TEMSYS_ENABLE_SAFETY_CHECKS`.

## Non-Finite Input Rejection

When any input sample is `NaN` or `Inf`, processing returns `TEMSYS_ERR_NON_FINITE` and sets `TEMSYS_FAULT_NON_FINITE_INPUT`. Controllers emit `safe_output` clamped to configured output limits without updating internal integrators or error history.

## Measurement Bounds

In `ctrl_pid`, `ctrl_imc`, and `ctrl_onoff`, setting `meas_min` and `meas_max` enables range validation. Leaving both at `0` disables the check. An out-of-range measurement sets `TEMSYS_FAULT_OUT_OF_RANGE`, emits `safe_output`, and returns `TEMSYS_ERR_FAULT_ACTIVE`.

## Stale-Sample Detection

In `ctrl_pid` and `ctrl_imc`, setting `stale_sample_limit` greater than `0` counts consecutive measurements whose absolute difference from the prior measurement is at most `stale_sample_epsilon`. Reaching the limit sets `TEMSYS_FAULT_STALE_SAMPLE`.

## Safe State

Calling `*_enter_safe_state()` latches `TEMSYS_FAULT_SAFE_STATE`, clears integral or error history, and outputs `safe_output` on subsequent steps until `*_clear_safe_state()` is called. Setting `auto_safe_on_fault` to `true` latches safe state automatically on range or stale-sample faults.

## Platform Notification Hook

All fault events call `temsys_port_notify_fault()` in `core/include/temsys_port.h`. Target firmware can override this hook to log faults or trigger hardware interlocks.
