# `flt_median`

N-dimensional fixed-window median filter.

## Specifications

* **Storage:** `flt_median_storage_t` and `FLT_MEDIAN_BUFFER_SIZE(dim, window_size)` elements of type `temsys_real_t`
* **Window length:** odd integer, at least 3
* **Safety:** rejects non-finite inputs without altering ring buffer when `TEMSYS_ENABLE_SAFETY_CHECKS` is enabled

## Core API

* `flt_median_init`, `flt_median_deinit`, `flt_median_reset`: lifecycle management
* `flt_median_process`: filter one sample vector across all channels
* `flt_median_process_scalar`: single-channel variant for `dim == 1`
* `flt_median_get_fault_flags` and `flt_median_clear_fault_flags`: sticky fault bitmask access
