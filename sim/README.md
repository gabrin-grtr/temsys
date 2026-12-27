# Simulation & SIL Evaluation Module

Host-only simulation engine for validating controllers, filters, and observers in closed loop without external runtime dependencies.

Use `sim` during development and automated testing to model physical plants, inject scheduled load disturbances or sensor faults, and compute quantitative control and DSP metrics. It is compiled only when `CSC_BUILD_SIM=ON` and is never included in production firmware builds.

## Architecture

```text
[ sim_signal ] ─► [ ctrl_* ] ─► [ sim_plant ] ─► [ sim_sensor ] ─► [ filter_* / ctrl_* ]
                                      │                  │
                                      └──────► [ sim_metrics / CSV ] ◄──────┘
```

* **`sim_schedule.h`:** unified time-window scheduler (`ALWAYS`, `ONCE`, `PERIODIC`) shared across disturbances, noise bursts, outliers, dropouts, and `NaN` injection.
* **`sim_signal`:** deterministic reference and excitation waveforms (`STEP`, `RAMP`, `SINE`, `CHIRP`).
* **`sim_plant`:** first-order (exact ZOH), second-order (RK4), integrator, and general discrete IIR ($B(z)/A(z)$) plants with optional transport delay, actuator clamping, deadzone, and scheduled load disturbance.
* **`sim_sensor`:** deterministic `xorshift32` PRNG, Gaussian white noise (Box-Muller), bias and linear drift, uniform quantization (`quantization_step`), outliers, frozen-sample dropouts, and `NaN` injection.
* **`sim_metrics`:** constant-memory online evaluator for IAE, ITAE, peak overshoot, settling time, steady-state error, control total variation (TV), RMSE, and SNR gain, plus optional CSV export.

## Specifications

| Property | Details |
| :--- | :--- |
| Headers | `include/sim_schedule.h`, `include/sim_signal.h`, `include/sim_plant.h`, `include/sim_sensor.h`, `include/sim_metrics.h` |
| Standard | C99 (`core/include/csc_types.h`) |
| Numeric type | `csc_real_t` (`float` by default, `double` if `CSC_USE_DOUBLE=ON`) |
| Memory model | Static caller-owned storage (`sim_plant_storage_t`, `sim_sensor_storage_t`, `sim_metrics_storage_t`) |

## Quick Start

```c
#include "sim_plant.h"
#include "sim_sensor.h"
#include "sim_metrics.h"
#include "ctrl_imc.h"

static sim_plant_storage_t plant_mem;
static sim_sensor_storage_t sensor_mem;
static sim_metrics_storage_t metrics_mem;
static ctrl_imc_storage_t imc_mem;
static csc_real_t imc_buf[CTRL_IMC_BUFFER_SIZE(1)];

sim_plant_config_t plant_cfg = SIM_PLANT_DEFAULT_FOPDT(0.01f, 2.0f, 0.5f, 0u, NULL);
sim_sensor_config_t sensor_cfg = SIM_SENSOR_DEFAULT(0.01f, 42u);
sensor_cfg.noise_std = 0.02f;

sim_metrics_config_t metrics_cfg = SIM_METRICS_DEFAULT(0.01f, 5.0f);
ctrl_imc_config_t imc_cfg = CTRL_IMC_CONFIG_DEFAULT(1u, 0.01f, 2.0f, 0.5f, 0.15f, imc_buf);

sim_plant_handle_t plant = NULL;
sim_sensor_handle_t sensor = NULL;
sim_metrics_handle_t metrics = NULL;
ctrl_imc_handle_t imc = NULL;

sim_plant_init(&plant_mem, &plant_cfg, &plant);
sim_sensor_init(&sensor_mem, &sensor_cfg, &sensor);
sim_metrics_init(&metrics_mem, &metrics_cfg, &metrics);
ctrl_imc_init(&imc_mem, &imc_cfg, &imc);

csc_real_t y_clean = 0.0f, y_meas = 0.0f, u = 0.0f;
for (size_t k = 0; k < 300; ++k) {
    sim_sensor_apply(sensor, y_clean, &y_meas);
    ctrl_imc_process_scalar(imc, 5.0f, y_meas, &u);
    sim_plant_step(plant, u, &y_clean);
    sim_metrics_update(metrics, 5.0f, y_clean, y_meas, y_clean, u);
}

sim_metrics_report_t report;
sim_metrics_get_report(metrics, &report);
```

## Building and Testing

From the repository root:

```bash
cmake -S . -B build -DCSC_BUILD_SIM=ON
cmake --build build
ctest --test-dir build --output-on-failure
```

To visualize exported CSV traces (`t_s,ref,y_clean,y_meas,u`), use the optional script in `tools/plot_sim.py`:

```bash
python3 tools/plot_sim.py trace.csv
```
