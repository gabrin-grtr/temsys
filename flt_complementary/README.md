# `flt_complementary`

N-dimensional complementary filter combining a slow source and a fast source.

## Mathematical Model

Direct mode:

$$
y[k] = \alpha x_{\text{fast}}[k] + (1 - \alpha) x_{\text{slow}}[k]
$$

Integrate mode:

$$
y[k] = \alpha (y[k-1] + r_{\text{fast}}[k] \Delta t) + (1 - \alpha) x_{\text{slow}}[k]
$$

## Specifications

* **Storage:** `flt_complementary_storage_t` and `FLT_COMPLEMENTARY_BUFFER_SIZE(dim)` elements of type `temsys_real_t`
* **Weighting:** explicit `alpha` in `[0, 1]` or time constant `time_constant_s`

## Core API

* `flt_complementary_init`, `flt_complementary_deinit`, `flt_complementary_reset`: lifecycle management
* `flt_complementary_process`: update one sample vector across all channels
* `flt_complementary_process_scalar`: single-channel variant for `dim == 1`
* `flt_complementary_get_fault_flags` and `flt_complementary_clear_fault_flags`: sticky fault bitmask access
