# `ctrl_imc`

N-dimensional Internal Model Control controller supporting first-order and second-order plant models without dead time.

## Mathematical Model

First-order model (`CTRL_IMC_ORDER_FIRST`):

$$
G_p(s) = \frac{k_p}{\tau_p s + 1}, \qquad F(s) = \frac{1}{\tau_c s + 1}
$$

$$
u[k] = u[k-1] + k_1 e[k] + k_2 e[k-1]
$$

Second-order model (`CTRL_IMC_ORDER_SECOND`):

$$
G_p(s) = \frac{k_p}{a_2 s^2 + a_1 s + 1}, \qquad F(s) = \frac{1}{(\tau_c s + 1)^2}
$$

$$
\Delta u[k] = k_{\Delta u} \Delta u[k-1] + k_1 e[k] + k_2 e[k-1] + k_3 e[k-2]
$$

## Specifications

* **Storage:** `ctrl_imc_storage_t` and `CTRL_IMC_BUFFER_SIZE(dim)` elements of type `temsys_real_t`
* **Modes:** `CTRL_IMC_MODE_AUTO` and `CTRL_IMC_MODE_MANUAL` with `ctrl_imc_track_output()`
* **Safety:** output saturation, slew-rate limiting, measurement bounds, per-channel stale-sample detection, and safe-state latching
* **Diagnostics:** optional read-only getters guarded by `TEMSYS_ENABLE_DIAGNOSTICS`
* **Limitations:** does not include transport delay; pair with `ctrl_dtc` for delayed plants

## Core API

* `ctrl_imc_init(storage, config, &imc)`: initialize instance using caller-allocated storage
* `ctrl_imc_deinit(imc)`: mark instance uninitialized
* `ctrl_imc_reset(imc)`: clear output history, error history, stale counters, and fault flags
* `ctrl_imc_process(imc, references, measurements, out_control_signals)`: compute one sample for all channels
* `ctrl_imc_process_scalar(imc, reference, measurement, &out_control_signal)`: single-channel variant for `dim == 1`
* `ctrl_imc_set_control_time_constant(imc, tau_c)`: update closed-loop time constant and recompute gains
* `ctrl_imc_set_control_time_constant_channel(imc, channel, tau_c)`: update one channel time constant
* `ctrl_imc_set_limits(imc, out_min, out_max)`: update saturation bounds for all channels
* `ctrl_imc_set_limits_channel(imc, channel, out_min, out_max)`: update saturation bounds for one channel
* `ctrl_imc_set_mode(imc, mode)` and `ctrl_imc_get_mode(imc, &mode)`: switch operating mode
* `ctrl_imc_track_output(imc, manual_outputs, references, measurements)`: preload state for manual to automatic transfer
* `ctrl_imc_set_measurement_limits(imc, meas_min, meas_max)`: configure measurement validity bounds
* `ctrl_imc_set_stale_detection(imc, sample_limit, epsilon)`: configure stale-sample detection
* `ctrl_imc_enter_safe_state(imc)` and `ctrl_imc_clear_safe_state(imc)`: control safe-state latching
* `ctrl_imc_get_fault_flags(imc, &flags)` and `ctrl_imc_clear_fault_flags(imc)`: read or clear fault flags
* `ctrl_imc_get_last_output`, `ctrl_imc_get_last_error`, `ctrl_imc_get_gains`, and `ctrl_imc_is_saturated`: diagnostic getters

## Quick Start

```c
#include "ctrl_imc.h"

static ctrl_imc_storage_t imc_storage;
static temsys_real_t imc_buffer[CTRL_IMC_BUFFER_SIZE(1)];

ctrl_imc_config_t cfg = CTRL_IMC_CONFIG_DEFAULT(1, 0.01f, 1.2f, 0.25f, 0.10f, imc_buffer);
cfg.out_min = -10.0f;
cfg.out_max = 10.0f;

ctrl_imc_handle_t imc = NULL;
if (ctrl_imc_init(&imc_storage, &cfg, &imc) == TEMSYS_OK) {
    temsys_real_t u = 0.0f;
    ctrl_imc_process_scalar(imc, 5.0f, 2.3f, &u);
    ctrl_imc_deinit(imc);
}
```
