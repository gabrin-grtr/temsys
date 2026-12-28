# `flt_notch`

N-dimensional biquad notch filter parameterized by center frequency and quality factor $Q$.

## Specifications

* **Storage:** `flt_notch_storage_t` and `FLT_NOTCH_BUFFER_SIZE(dim)` elements of type `temsys_real_t`
* **Frequency domain:** strictly between 0 Hz and `sample_rate_hz / 2`
* **Safety:** rejects non-finite inputs without altering state when `TEMSYS_ENABLE_SAFETY_CHECKS` is enabled

## Core API

* `flt_notch_init`, `flt_notch_deinit`, `flt_notch_reset`: lifecycle management
* `flt_notch_set_frequency`: update center frequency and quality factor at runtime
* `flt_notch_process`: filter one sample vector across all channels
* `flt_notch_process_scalar`: single-channel variant for `dim == 1`
* `flt_notch_get_fault_flags` and `flt_notch_clear_fault_flags`: sticky fault bitmask access
