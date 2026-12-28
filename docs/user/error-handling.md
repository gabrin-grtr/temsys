# Error Handling

Every public function returns `temsys_status_t` and records persistent runtime conditions in `temsys_fault_flags_t`.

## Status Codes

| Code | Value | Meaning |
| :--- | :---: | :--- |
| `TEMSYS_OK` | `0` | Operation succeeded |
| `TEMSYS_ERR_INVALID_ARG` | `-1` | Null pointer, zero dimension, out-of-bounds channel, or invalid parameter |
| `TEMSYS_ERR_INVALID_STATE` | `-2` | Uninitialized handle or invalid call sequence |
| `TEMSYS_ERR_NO_MEM` | `-3` | Heap allocation failed in optional create API |
| `TEMSYS_ERR_NON_FINITE` | `-4` | Input contained `NaN` or `Inf` |
| `TEMSYS_ERR_FAULT_ACTIVE` | `-5` | Safe state, range fault, stale-sample fault, or innovation gate rejected the step |
| `TEMSYS_ERR_NOT_SUPPORTED` | `-6` | Requested operation is unavailable in the active build |

## Fault Flags

| Flag | Bit | Cause |
| :--- | :---: | :--- |
| `TEMSYS_FAULT_NONE` | `0` | No faults recorded |
| `TEMSYS_FAULT_NON_FINITE_INPUT` | `1 << 0` | Sample or argument was `NaN` or `Inf` |
| `TEMSYS_FAULT_SATURATED` | `1 << 1` | Controller output hit `out_min` or `out_max` |
| `TEMSYS_FAULT_RATE_LIMITED` | `1 << 2` | Output or setpoint hit slew-rate or acceleration limits |
| `TEMSYS_FAULT_SAFE_STATE` | `1 << 3` | Safe state is latched |
| `TEMSYS_FAULT_STALE_SAMPLE` | `1 << 4` | Consecutive measurements stayed within stale tolerance |
| `TEMSYS_FAULT_OUT_OF_RANGE` | `1 << 5` | Measurement exceeded configured bounds or innovation gate |

## Recovery Contract

* Fault flags remain set until explicitly cleared with `*_clear_fault_flags()` or `*_reset()`.
* On `TEMSYS_ERR_NON_FINITE`, filter and observer internal states remain unchanged.
* Clearing `TEMSYS_FAULT_SAFE_STATE` requires calling `*_clear_safe_state()` before normal processing resumes.
