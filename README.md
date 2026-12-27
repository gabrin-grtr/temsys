# Temsys

Modular C library collection for signal filtering, state estimation, and dynamic system control. Runs on desktop Linux and embedded microcontrollers without external runtime dependencies.

## Included Modules

| Module | Domain | Description |
| :--- | :--- | :--- |
| `core` | Core | Shared status codes, numeric types, fault flags, and platform hooks |
| `filter_lpf` | Signal Processing | Smooths signals by removing high-frequency noise |
| `filter_ema` | Signal Processing | Smooths readings with higher weight on recent samples |
| `filter_abg` | Observers | Estimates position, velocity, and acceleration from position |
| `att_madgwick` | Attitude Estimation | Computes 3D orientation from inertial and magnetic sensors |
| `ctrl_pid` | Control | Regulates physical variables toward a reference using PID control |
| `ctrl_imc` | Control | Regulates first-order systems from physical plant parameters |
| `sim` | Simulation (Host) | Models plants, sensor faults, and closed-loop metrics for SIL testing (`TEMSYS_BUILD_SIM=ON`) |

## Specifications

* Language: C99
* Memory model: static allocation by default (`TEMSYS_ENABLE_DYNAMIC_ALLOC=OFF`)
* Error handling: all modules return `temsys_status_t` (`TEMSYS_OK == 0`, negative on failure) and reject non-finite inputs (`NaN` / `Inf`) without corrupting internal state
* Build system: CMake 3.16 or higher

## Building and Testing

Configure, build, and run host unit tests:

```bash
cmake -S . -B build
cmake --build build
ctest --test-dir build --output-on-failure
```

### Build Options

| Option | Default | Description |
| :--- | :--- | :--- |
| `TEMSYS_ENABLE_DYNAMIC_ALLOC` | `OFF` | Enable optional `<mod>_create` / `<mod>_destroy` heap APIs |
| `TEMSYS_USE_DOUBLE` | `OFF` | Use `double` instead of `float` for `temsys_real_t` |
| `TEMSYS_STRICT_WARNINGS` | `ON` | Enable `-Wall -Wextra -Werror -Wpedantic -Wshadow -Wconversion` |
| `TEMSYS_ENABLE_SANITIZERS` | `OFF` | Enable ASan and UBSan on host builds |
| `TEMSYS_BUILD_SIM` | `OFF` | Build the host-only `sim` module, `temsys_studio` bridge, and SIL tests |
| `TEMSYS_BUILD_<MODULE>` | `ON` | Enable or disable individual module targets |

### Integration in Specific Environments

* **CMake projects:** Link individual targets (such as `temsys::ctrl_pid`) or `temsys::all` to include every enabled module.
* **ESP-IDF:** Add the repository path to `EXTRA_COMPONENT_DIRS` in your root `CMakeLists.txt` and list the required modules in `REQUIRES`.
* **Direct source integration:** Add `core/include/` and the `include/` and `src/` directories of each selected module to your build.

## License and Contact

Distributed under the Apache-2.0 license (see [LICENSE](LICENSE)).

* Author: Gabriel Rincon (Gartur)
* Email: `gabrin.grtr@gmail.com`
* GitHub: https://github.com/gabrin-grtr
