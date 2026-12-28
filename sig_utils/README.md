# `sig_utils`

Signal conditioning helpers, angle unwrapping, Welford statistics, redundant sensor voting, CUSUM event detection, and I/Q phase and frequency functions.

## Specifications

* **Storage:** caller-owned structs; no dynamic allocation
* **Precision:** follows `temsys_real_t`
* **Safety:** non-finite checks honor `TEMSYS_ENABLE_SAFETY_CHECKS`

## Core API

* `sig_utils_clamp`, `sig_utils_deadzone`, `sig_utils_wrap_pi`, `sig_utils_hysteresis_step`: inline conditioning helpers
* `sig_utils_quadrature_mix` and `sig_utils_envelope`: inline I/Q mixing and magnitude helpers
* `sig_utils_unwrap_init`, `sig_utils_unwrap_reset`, `sig_utils_unwrap_step`: phase unwrapper
* `sig_utils_inst_freq_step`: instantaneous frequency estimation from I/Q samples
* `sig_utils_stats_init`, `sig_utils_stats_reset`, `sig_utils_stats_update`, `sig_utils_stats_get`: incremental mean, variance, RMS, minimum, and maximum
* `sig_utils_vote`: median or inverse-variance voting across 1 to 8 channels with spread exclusion
* `sig_utils_cusum_init`, `sig_utils_cusum_reset`, `sig_utils_cusum_update`: bilateral CUSUM event detector
