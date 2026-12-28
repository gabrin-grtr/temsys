# `flt_biquad`

N-dimensional cascaded second-order sections IIR filter in Direct Form II Transposed.

## Mathematical Model

For each section with $a_0$ normalized to 1:

$$
H(z) = \frac{b_0 + b_1 z^{-1} + b_2 z^{-2}}{1 + a_1 z^{-1} + a_2 z^{-2}}
$$

Uses a first-order update when every section has `b2 == 0` and `a2 == 0`.

## Specifications

* **Storage:** `flt_biquad_storage_t` and `FLT_BIQUAD_BUFFER_SIZE(dim, num_sections)` elements of type `temsys_real_t`
* **Safety:** rejects non-finite inputs without altering state when `TEMSYS_ENABLE_SAFETY_CHECKS` is enabled

## Core API

* `flt_biquad_init`, `flt_biquad_deinit`, `flt_biquad_reset`: lifecycle management
* `flt_biquad_process`: filter one sample vector across all channels
* `flt_biquad_process_scalar`: single-channel variant for `dim == 1`
* `flt_biquad_get_fault_flags` and `flt_biquad_clear_fault_flags`: sticky fault bitmask access
