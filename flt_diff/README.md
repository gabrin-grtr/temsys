# `flt_diff`

N-dimensional filtered discrete differentiator using backward Euler.

## Mathematical Model

$$
d[k] = a d[k-1] + b (x[k] - x[k-1]), \qquad a = \frac{\tau_d}{\tau_d + \Delta t}, \quad b = \frac{1}{\tau_d + \Delta t}
$$

Reduces to raw finite difference when `filter_tau_s` is 0.

## Specifications

* **Storage:** `flt_diff_storage_t` and `FLT_DIFF_BUFFER_SIZE(dim)` elements of type `temsys_real_t`
* **Safety:** rejects non-finite inputs without altering state when `TEMSYS_ENABLE_SAFETY_CHECKS` is enabled

## Core API

* `flt_diff_init`, `flt_diff_deinit`, `flt_diff_reset`: lifecycle management
* `flt_diff_process`: differentiate one sample vector across all channels
* `flt_diff_process_scalar`: single-channel variant for `dim == 1`
* `flt_diff_get_fault_flags` and `flt_diff_clear_fault_flags`: sticky fault bitmask access
