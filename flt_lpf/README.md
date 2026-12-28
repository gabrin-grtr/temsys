# First-Order Low-Pass Filter

Smooths noisy sensor readings by attenuating rapid high-frequency fluctuations while preserving slower underlying trends.

Use `flt_lpf` when you want to specify a physical $-3\text{ dB}$ cutoff frequency in Hertz alongside your sampling period. If you prefer thinking in terms of sample window length, consider [`flt_ema`](../flt_ema/README.md).

## Mathematical Model

Each channel applies a discrete first-order IIR recurrence:

$$
y[k] = \alpha u[k] + (1 - \alpha) y[k-1]
$$

When initialized in cutoff mode (`FLT_LPF_INIT_CUTOFF`), $\alpha$ is derived from the continuous transfer function $H(s) = \frac{\omega_c}{s + \omega_c}$ via Backward-Euler discretization:

$$
\alpha = \frac{2 \pi f_c \Delta t}{1 + 2 \pi f_c \Delta t}
$$

## Initialization Modes & Runtime Behavior

* **Direct mode (`FLT_LPF_INIT_DIRECT`):** configure smoothing directly with $\alpha \in (0, 1]$, where $\alpha = 1$ passes the input unchanged.
* **Cutoff mode (`FLT_LPF_INIT_CUTOFF`):** configure with physical cutoff frequency $f_c$ (`[Hz]`) and sampling period $\Delta t$ (`[s]`).
* **State preloading:** call `flt_lpf_set_state()` after initialization to seed `y[-1]` with the first sensor reading and avoid startup transients from zero.
* **Non-finite protection:** if any input sample is `NaN` or `Inf`, `flt_lpf_process()` sets `TEMSYS_FAULT_NON_FINITE_INPUT` and returns `TEMSYS_ERR_NON_FINITE` without altering internal state.

## Specifications & Configuration

| Property | Details |
| :--- | :--- |
| Header | `include/flt_lpf.h` |
| Standard | C99 (`core/include/temsys_types.h`) |
| Numeric type | `temsys_real_t` (`float` by default, `double` if `TEMSYS_USE_DOUBLE=ON`) |
| State buffer | `FLT_LPF_BUFFER_SIZE(dim)` elements of `temsys_real_t` |
| Static storage | `flt_lpf_storage_t` (caller-owned, zero heap by default) |

### Parameters, Units, and Domains

| Field | Unit | Valid Domain | Default (zero-init) |
| :--- | :--- | :--- | :--- |
| `dim` | — | `> 0` | Mandatory |
| `mode` | — | `FLT_LPF_INIT_DIRECT` or `CUTOFF` | `FLT_LPF_INIT_DIRECT` |
| `memory_buffer` | — | Size `FLT_LPF_BUFFER_SIZE(dim)` | Mandatory for `init` |
| `alpha` / `alpha_array` | — | `(0.0, 1.0]` | Mandatory in `DIRECT` |
| `cutoff_freq_hz` / `cutoff_freq_hz_array` ($f_c$) | `Hz` | `> 0` | Mandatory in `CUTOFF` |
| `sample_period_s` ($\Delta t$) | `s` | `> 0` | Mandatory in `CUTOFF` |

## Core API Reference

### Lifecycle

* `flt_lpf_init(storage, config, &filter)` — initializes the filter in caller-owned `flt_lpf_storage_t` and `config->memory_buffer`.
* `flt_lpf_deinit(filter)` — marks a statically initialized filter as uninitialized.
* `flt_lpf_create(config, &filter)` / `flt_lpf_destroy(filter)` — optional heap-allocated lifecycle when `TEMSYS_ENABLE_DYNAMIC_ALLOC=1`.
* `flt_lpf_reset(filter)` — zeros all channel states and clears active fault flags.

### Execution & State

* `flt_lpf_process(filter, input, out_filtered)` — filters all `dim` channels. `out_filtered` may be `NULL` to update internal state only.
* `flt_lpf_process_scalar(filter, input, &out_filtered)` — single-channel convenience wrapper (requires `dim == 1`).
* `flt_lpf_set_state(filter, initial_values)` — preloads `y[k-1]` across all channels (rejects non-finite values).
* `flt_lpf_get_output(filter, out_values)` — copies current filtered state without advancing a sample.
* `flt_lpf_get_fault_flags(filter, &flags)` / `flt_lpf_clear_fault_flags(filter)` — reads or clears sticky `temsys_fault_flags_t`.

## Quick Start

### Scalar Example

Initialize a 1D low-pass filter with a $10\text{ Hz}$ cutoff at $100\text{ Hz}$ sampling ($\Delta t = 0.01\text{ s}$) using `FLT_LPF_CONFIG_CUTOFF`:

```c
#include "flt_lpf.h"

static flt_lpf_storage_t lpf_storage;
static temsys_real_t lpf_buffer[FLT_LPF_BUFFER_SIZE(1)];

flt_lpf_config_t cfg = FLT_LPF_CONFIG_CUTOFF(1, 10.0f, 0.01f, lpf_buffer);
flt_lpf_handle_t lpf = NULL;

if (flt_lpf_init(&lpf_storage, &cfg, &lpf) == TEMSYS_OK) {
    temsys_real_t y = 0.0f;
    flt_lpf_process_scalar(lpf, 3.14f, &y);
    flt_lpf_deinit(lpf);
}
```

### Multi-Channel Example

Assign distinct $-3\text{ dB}$ cutoff frequencies per channel with `cutoff_freq_hz_array`:

```c
static flt_lpf_storage_t lpf_3d_storage;
static temsys_real_t lpf_3d_buffer[FLT_LPF_BUFFER_SIZE(3)];

const temsys_real_t fc[3] = { 5.0f, 10.0f, 15.0f };
flt_lpf_config_t cfg_3d = {
    .dim = 3,
    .mode = FLT_LPF_INIT_CUTOFF,
    .cutoff_freq_hz_array = fc,
    .sample_period_s = 0.01f,
    .memory_buffer = lpf_3d_buffer,
};

flt_lpf_handle_t lpf_3d = NULL;
flt_lpf_init(&lpf_3d_storage, &cfg_3d, &lpf_3d);

const temsys_real_t in[3] = { 1.0f, 2.0f, 3.0f };
temsys_real_t out[3] = {0};
flt_lpf_process(lpf_3d, in, out);
```

## Building, Testing & Integration

From the repository root, build and run host unit tests:

```bash
cmake -S . -B build
cmake --build build
ctest --test-dir build --output-on-failure
```

* **CMake:** link `temsys::flt_lpf` for this module alone, or `temsys::all` for the full collection.
* **ESP-IDF:** add the repository path to `EXTRA_COMPONENT_DIRS` or place `core` and `flt_lpf` inside `components/`.
* **Direct source integration:** add `core/include/`, `flt_lpf/include/`, and `flt_lpf/src/flt_lpf.c` to your build.
