# Simulation

The `sim/` directory runs closed-loop tests on desktop hosts without target hardware.

## Available Blocks

| Block | Purpose |
| :--- | :--- |
| `sim_schedule` | Activates events continuously, once, or periodically |
| `sim_signal` | Generates step, ramp, sine, and chirp waveforms |
| `sim_plant` | Models first-order, second-order, integrator, and discrete IIR plants |
| `sim_sensor` | Injects bias, drift, Gaussian noise, quantization, outliers, dropouts, and `NaN` |
| `sim_metrics` | Computes IAE, ITAE, overshoot, settling time, steady-state error, TV, RMSE, and SNR gain |
| `sim_rls` | Estimates one or two linear plant parameters recursively |
| `sim_bridge` | Exposes selected simulations through the `temsys_studio` shared library |

## Closed-Loop Signal Flow

```mermaid
flowchart LR
    Sig[sim_signal] --> Ctrl[Controller]
    Ctrl --> Plant[sim_plant]
    Plant --> Sens[sim_sensor]
    Sens --> Ctrl
    Plant --> Met[sim_metrics]
    Sens --> Met
```

## Running the Simulation Tests

```bash
cmake -S . -B build -DTEMSYS_BUILD_SIM=ON
cmake --build build -j
ctest --test-dir build -R test_sim_host --output-on-failure
```
