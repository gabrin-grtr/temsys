# `sig_utils`

## Summary

Provides inline signal conditioning helpers, phase unwrapping, incremental statistics, redundant sensor voting, CUSUM event detection, and I/Q frequency estimation.

## Storage

Caller-owned component structs.

## Parameters

Unit symbols follow [Units and Conventions](../docs/user/units.md).

| Field | Unit | Domain | Default |
| :--- | :--- | :--- | :--- |
| `max_spread` | sig | any finite value | `<= 0` disables exclusion |
| `drift` | sig | `>= 0` | required |
| `threshold` | sig | `> 0` | required |

## Constraints

* `sig_utils_vote` supports between 1 and 8 channels.
* Runtime non-finite checks honor `TEMSYS_ENABLE_SAFETY_CHECKS`.

## Core Functions

* Conditioning: `sig_utils_clamp`, `sig_utils_deadzone`, `sig_utils_wrap_pi`, `sig_utils_hysteresis_step`
* I/Q helpers: `sig_utils_quadrature_mix`, `sig_utils_envelope`, `sig_utils_inst_freq_step`
* Phase unwrapping: `sig_utils_unwrap_init`, `sig_utils_unwrap_reset`, `sig_utils_unwrap_step`
* Statistics: `sig_utils_stats_init`, `sig_utils_stats_reset`, `sig_utils_stats_update`, `sig_utils_stats_get`
* Voting: `sig_utils_vote`
* Event detection: `sig_utils_cusum_init`, `sig_utils_cusum_reset`, `sig_utils_cusum_update`

## Minimal Example

```c
#include "sig_utils.h"

sig_utils_stats_t stats;
sig_utils_stats_summary_t summary;
if (sig_utils_stats_init(&stats) == TEMSYS_OK) {
    sig_utils_stats_update(&stats, 4.0f);
    sig_utils_stats_get(&stats, &summary);
}
```
