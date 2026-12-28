# Temsys

Modular C library collection for signal conditioning, filtering, state observation, attitude estimation, and feedback control on Linux and embedded microcontrollers.

## Module Catalog

| Prefix | Domain | Modules |
| :--- | :--- | :--- |
| `core` | Shared Infrastructure | `temsys_config.h`, `temsys_types.h`, `temsys_port.h`, `att_math.h` |
| `sig` | Signal Utilities and Spectral Analysis | `sig_utils`, `sig_spectral` |
| `flt` | Causal Filtering | `flt_lpf`, `flt_ema`, `flt_abg`, `flt_median`, `flt_biquad`, `flt_notch`, `flt_complementary`, `flt_diff` |
| `obs` | State Observation | `obs_kalman` |
| `att` | Attitude Estimation | `att_madgwick`, `att_mahony` |
| `ctrl` | Control and Compensation | `ctrl_pid`, `ctrl_imc`, `ctrl_dtc`, `ctrl_onoff`, `ctrl_ramp`, `ctrl_leadlag`, `ctrl_autotune` |
| `sim` | Host Simulation | `sim_schedule`, `sim_signal`, `sim_plant`, `sim_sensor`, `sim_metrics`, `sim_interface`, `sim_rls`, `sim_bridge` |

## Navigation

* [Documentation Index](docs/index.md) for reading paths by role
* [Installation Guide](docs/user/installation.md) for CMake, ESP-IDF, and direct source integration
* [Selection Guide](docs/user/selection-guide.md) for choosing modules by task
* [Architecture](docs/dev/architecture.md) for internal design and dependencies
* [Changelog](CHANGELOG.md) for version history
* [Agent Guidelines](AGENTS.md) for repository maintenance agents
* [Consumer Index](llms.txt) for integration agents

## Quick Build

```bash
cmake -S . -B build
cmake --build build
ctest --test-dir build --output-on-failure
```

## Contributors

* **Author and Maintainer:** Gabriel Rincon (Gartur)
  * Email: `gabrin.grtr@gmail.com`
  * GitHub: https://github.com/gabrin-grtr
* **AI Collaboration:** Gemini Antigravity (Google DeepMind)

## License

Apache-2.0 license. Copyright 2026 Gabriel Rincon (Gartur). See [LICENSE](LICENSE).
