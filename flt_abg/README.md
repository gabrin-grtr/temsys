# Alpha-Beta-Gamma Tracking Filter

Estimates smooth position, velocity, and acceleration from noisy position measurements alone (such as encoders, ultrasonic rangers, or GPS coordinates), without matrix inversions or covariance storage.

Use `flt_abg` when you need clean velocity or acceleration estimates for state feedback or [`ctrl_pid`](../ctrl_pid/README.md) external derivative input.

## Mathematical Model

For each channel at sampling period $\Delta t$ (`sample_period_s`), the filter predicts the next kinematic state and corrects it using the measurement residual $r[k]$:

$$
\begin{aligned}
x_{\text{pred}} &= x[k-1] + \Delta t v[k-1] + \frac{1}{2}\Delta t^2 a[k-1] \\
v_{\text{pred}} &= v[k-1] + \Delta t a[k-1] \\
r[k] &= z[k] - x_{\text{pred}} \\
x[k] &= x_{\text{pred}} + \alpha r[k] \\
v[k] &= v_{\text{pred}} + \frac{\beta}{\Delta t} r[k] \\
a[k] &= a[k-1] + \frac{2\gamma}{\Delta t^2} r[k]
\end{aligned}
$$

In statistical mode (`FLT_ABG_INIT_STATISTICAL`), optimal steady-state gains are computed from the Kalata tracking index $\lambda = \frac{\Delta t^2 \cdot m}{\sigma_v^2}$ (where $m$ is `maneuverability` and $\sigma_v^2$ is `measurement_noise`) by solving $2s^3 + (\lambda - 6)s^2 + (\lambda + 6)s - 2 = 0$ via Newton-Raphson:

$$
\alpha = 1 - s^2, \qquad \beta = 2(s^2 - 2s + 1), \qquad \gamma = \frac{\beta^2}{\alpha}
$$

## Output Structures & Initialization Modes

* **Direct mode (`FLT_ABG_INIT_DIRECT`):** supply $\alpha, \beta, \gamma$ directly within the stability region $\alpha \in (0, 1)$, $\beta > 0$, $\gamma > 0$, and $2\alpha + \beta + 0.5\gamma < 4$.
* **Statistical mode (`FLT_ABG_INIT_STATISTICAL`):** derive optimal steady-state gains automatically from process `maneuverability` and `measurement_noise`.
* **Flexible outputs:** in N-D mode, `flt_abg_output_t` holds caller-owned arrays `position`, `velocity`, and `acceleration`; any pointer may be `NULL` if that derivative is not needed. Scalar mode fills `flt_abg_output_scalar_t` directly.
* **Non-finite protection:** rejects `NaN`/`Inf` position measurements with `TEMSYS_ERR_NON_FINITE` and sets `TEMSYS_FAULT_NON_FINITE_INPUT` without corrupting state estimates.

## Specifications & Configuration

| Property | Details |
| :--- | :--- |
| Header | `include/flt_abg.h` |
| Standard | C99 (`core/include/temsys_types.h`) |
| Numeric type | `temsys_real_t` (`float` by default, `double` if `TEMSYS_USE_DOUBLE=ON`) |
| State buffer | `FLT_ABG_BUFFER_SIZE(dim)` elements of `temsys_real_t` |
| Static storage | `flt_abg_storage_t` (caller-owned, zero heap by default) |

### Parameters, Units, and Domains

| Field | Unit | Valid Domain | Default (zero-init) |
| :--- | :--- | :--- | :--- |
| `dim` | — | `> 0` | Mandatory |
| `mode` | — | `DIRECT` or `STATISTICAL` | `FLT_ABG_INIT_DIRECT` |
| `sample_period_s` ($\Delta t$) | `s` | `> 0` | Mandatory |
| `memory_buffer` | — | Size `FLT_ABG_BUFFER_SIZE(dim)` | Mandatory for `init` |
| `direct.alpha`, `beta`, `gamma` | — | `0 < a < 1`, `b, g > 0`, `2a + b + 0.5g < 4` | Mandatory in `DIRECT` |
| `statistical.maneuverability`, `measurement_noise` | — | Both `> 0` | Mandatory in `STATISTICAL` |
| `position`, `velocity`, `acceleration` | `unit`, `unit/s`, `unit/s²` | Finite | Output / `set_state` |

## Core API Reference

### Lifecycle

* `flt_abg_init(storage, config, &filter)` — initializes the observer in caller-owned `flt_abg_storage_t` and `config->memory_buffer`.
* `flt_abg_deinit(filter)` — marks a statically initialized observer as uninitialized.
* `flt_abg_create(config, &filter)` / `flt_abg_destroy(filter)` — optional heap-allocated lifecycle when `TEMSYS_ENABLE_DYNAMIC_ALLOC=1`.
* `flt_abg_reset(filter)` — zeros position, velocity, acceleration, and active fault flags.

### Execution & State

* `flt_abg_process(filter, raw_position, &out_state)` — processes an N-D position vector; `out_state` (or individual member pointers) may be `NULL`.
* `flt_abg_process_scalar(filter, raw_position, &out_state)` — single-channel convenience wrapper (requires `dim == 1`).
* `flt_abg_set_state(filter, pos, vel, acc)` / `flt_abg_set_state_scalar(...)` — seeds initial kinematic states (`NULL` pointers keep current values).
* `flt_abg_get_state(filter, &out_state)` / `flt_abg_get_state_scalar(...)` — retrieves current estimates without advancing a sample.
* `flt_abg_get_coefficients(filter, alpha, beta, gamma)` — retrieves computed $\alpha, \beta, \gamma$ per channel (any pointer may be `NULL`).
* `flt_abg_get_fault_flags(filter, &flags)` / `flt_abg_clear_fault_flags(filter)` — reads or clears sticky `temsys_fault_flags_t`.

## Quick Start

### Scalar Example

Initialize a 1D ABG observer with `FLT_ABG_CONFIG_DEFAULT` and read filtered position, velocity, and acceleration:

```c
#include "flt_abg.h"

static flt_abg_storage_t abg_storage;
static temsys_real_t abg_buffer[FLT_ABG_BUFFER_SIZE(1)];

flt_abg_config_t cfg = FLT_ABG_CONFIG_DEFAULT(1, 0.01f, 0.4f, 0.1f, 0.01f, abg_buffer);
flt_abg_handle_t abg = NULL;

if (flt_abg_init(&abg_storage, &cfg, &abg) == TEMSYS_OK) {
    flt_abg_output_scalar_t out = {0};
    flt_abg_process_scalar(abg, 1.25f, &out);
    flt_abg_deinit(abg);
}
```

### Multi-Channel Example

Track two axes simultaneously using `flt_abg_output_t` backed by caller-owned arrays:

```c
static flt_abg_storage_t abg_2d_storage;
static temsys_real_t abg_2d_buffer[FLT_ABG_BUFFER_SIZE(2)];

flt_abg_config_t cfg_2d = FLT_ABG_CONFIG_DEFAULT(2, 0.01f, 0.4f, 0.1f, 0.01f, abg_2d_buffer);
flt_abg_handle_t abg_2d = NULL;
flt_abg_init(&abg_2d_storage, &cfg_2d, &abg_2d);

const temsys_real_t pos_in[2] = { 1.2f, -0.5f };
temsys_real_t pos[2] = {0}, vel[2] = {0}, acc[2] = {0};
flt_abg_output_t out_2d = { .position = pos, .velocity = vel, .acceleration = acc };
flt_abg_process(abg_2d, pos_in, &out_2d);
```

## Building, Testing & Integration

From the repository root, build and run host unit tests:

```bash
cmake -S . -B build
cmake --build build
ctest --test-dir build --output-on-failure
```

* **CMake:** link `temsys::flt_abg` for this module alone, or `temsys::all` for the full collection.
* **ESP-IDF:** add the repository path to `EXTRA_COMPONENT_DIRS` or place `core` and `flt_abg` inside `components/`.
* **Direct source integration:** add `core/include/`, `flt_abg/include/`, and `flt_abg/src/flt_abg.c` to your build.
