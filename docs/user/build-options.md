# Build Options

Configure Temsys at compile time through CMake options or preprocessor definitions in `core/include/temsys_config.h`.

## Memory and Precision

| Option | Default | Effect |
| :--- | :--- | :--- |
| `TEMSYS_ENABLE_DYNAMIC_ALLOC` | `OFF` | Exposes heap-allocated create and destroy functions where implemented |
| `TEMSYS_USE_DOUBLE` | `OFF` | Sets `temsys_real_t` to `double` instead of `float` |

## Safety and Diagnostics

| Option | Default | Effect |
| :--- | :--- | :--- |
| `TEMSYS_ENABLE_SAFETY_CHECKS` | `ON` | Compiles runtime non-finite input, range, and stale-sample checks |
| `TEMSYS_ENABLE_DIAGNOSTICS` | `ON` | Compiles optional read-only diagnostic getters |

## Compiler Optimization

| Option | Default | Effect |
| :--- | :--- | :--- |
| `TEMSYS_ENABLE_GC_SECTIONS` | `ON` | Enables function and data sections with linker garbage collection |
| `TEMSYS_ENABLE_LTO` | `OFF` | Enables link-time optimization |
| `TEMSYS_STRICT_WARNINGS` | `ON` | Enables `-Wall -Wextra -Werror -Wpedantic -Wshadow -Wconversion` |
| `TEMSYS_ENABLE_SANITIZERS` | `OFF` | Enables AddressSanitizer and UndefinedBehaviorSanitizer on host builds |

## Target Selection

| Option | Default | Effect |
| :--- | :--- | :--- |
| `TEMSYS_BUILD_SIM` | `ON` | Builds the host `sim` module, integration tests, and the `temsys_studio` bridge when `TEMSYS_ENABLE_DYNAMIC_ALLOC` is `ON` |
| `TEMSYS_BUILD_BENCHMARKS` | `OFF` | Builds host latency benchmarks under `sim/bench/` |
| `TEMSYS_BUILD_<MODULE>` | `ON` | Enables or disables an individual module target |
| `BUILD_TESTING` | `ON` | Builds host unit tests |
