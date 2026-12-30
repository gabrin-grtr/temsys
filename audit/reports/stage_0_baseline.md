# Stage 0 Verification Report: Baseline, Static Analysis, ABI, and Footprint (v0.7.0)

## Scope and Key Findings

Stage 0 evaluates Temsys v0.7.0 across a 14-profile build matrix, 22 isolated single-module builds, 132 header self-containment compilations, dependency graph analysis, ELF symbol and section-size inspection, `-fstack-usage` stack bounds, GDB DWARF struct-layout inspection, linker dead-code elimination, and `-ffreestanding` translation.

* **Commit:** `e3af1a7d1a9a6452e9ae56413a7ff541bccf6d0a` (`feat/v0.7-numerical-hardening`, `v0.7.0`)
* **Toolchain:** `gcc (GCC) 16.2.1 20261029 (Red Hat 16.2.1-3)`, CMake, Ninja, GNU binutils (`nm`, `size`, `objdump`, `readelf`), GDB, and Doxygen
* **Modules Verified:** 23 modules (including `obs_ekf`), 33 public headers, and 28 C source files

### Headline Metrics

* **Build Matrix:** 14 / 14 profiles configured and built (`0` warnings in 13 profiles; `35` `-Wfloat-equal` warnings in `M02_static_f32_ultrastrict`; `0` `-fanalyzer` warnings in `M11` and `M12`; `0` `-Wdouble-promotion` warnings repository-wide).
* **Isolated Single-Module Builds:** 22 / 22 targets built standalone without pulling sibling modules.
* **Header Self-Containment:** 132 / 132 checks passed (33 public headers across C99/C++17 and `f32`/`f64`).
* **Doxygen Generation:** 0 warnings across all 33 public headers.
* **Freestanding and DCE Isolation:** 21 / 21 embedded source units compiled under `-ffreestanding` with zero `<stdlib.h>` includes in static mode; `--gc-sections` linked only the three `flt_ema_*` symbols (`1,754 B` `.text`, `472 B` `.data`, `8 B` `.bss`) with zero unrelated module symbols.
* **Embedded Footprint (`M13`, `float32 -Os`, 21 embedded `.a` archives):** `55,196 B` total `.text + .rodata`, `0 B` `.data`, `0 B` `.bss`, zero mutable globals, zero `double` libm calls, zero OS I/O imports, and zero heap symbol imports across all 21 archives and `libtemsys_sim.a`. `temsys_studio` is gated on `TEMSYS_ENABLE_DYNAMIC_ALLOC=ON` (`sim/CMakeLists.txt`).
* **Storage ABI Overhead:** `0.0%` overhead across all 22 `*_storage_t` types (`2,608 B == 2,608 B` in `float32`; `3,992 B == 3,992 B` in `float64`), zero byte-array casts, and zero outer-struct static-assert defects. (`obs_ekf_storage_t` is `400 B` in `f32` / `760 B` in `f64`, housing the `work[36]` scratch matrix off the call stack.)
* **Stack Usage (`-fstack-usage`):** 0 single-function frames and 0 worst-case call chains exceed `512 B` in both `float32 -Os` (`266` functions, peak single frame `240 B` in `att_madgwick_update_9dof`, `obs_ekf_predict` call chain `272 B`) and `float64 -Os` (`326` functions, peak single frame `384 B` in `att_madgwick_update_9dof`, `obs_ekf_predict` call chain `320 B`).

---

## Build Matrix Results

| Profile ID | Precision / Alloc | Configure | Build | Warnings | Primary Categories |
| :--- | :--- | :---: | :---: | :---: | :--- |
| `M01_static_f32_O2` | `f32` / static | Pass | Pass | 0 | — |
| `M02_static_f32_ultrastrict` | `f32` / static | Pass | Pass | 35 | `-Wfloat-equal` (35) |
| `M03_dynamic_f64_sanitizers` | `f64` / dynamic | Pass | Pass | 0 | — |
| `M04_mcu_stripped_f32_Os_LTO` | `f32` / static | Pass | Pass | 0 | — |
| `M05_static_f64_stripped_O3_LTO` | `f64` / static | Pass | Pass | 0 | — |
| `M06_dynamic_f32_safetyON_diagOFF` | `f32` / dynamic | Pass | Pass | 0 | — |
| `M07_static_f32_safetyOFF_diagON` | `f32` / static | Pass | Pass | 0 | — |
| `M08_static_f32_O0_debug` | `f32` / static | Pass | Pass | 0 | — |
| `M09_iso_c99_pedantic` | `f32` / static | Pass | Pass | 0 | — |
| `M10_iso_c11_pedantic` | `f32` / static | Pass | Pass | 0 | — |
| `M11_gcc_fanalyzer_static_f32` | `f32` / static | Pass | Pass | 0 | — |
| `M12_gcc_fanalyzer_dynamic_f64` | `f64` / dynamic | Pass | Pass | 0 | — |
| `M13_mcu_footprint_Os_stack_usage` | `f32` / static | Pass | Pass | 0 | — |
| `M14_mcu_footprint_f64_Os_stack_usage` | `f64` / dynamic | Pass | Pass | 0 | — |

---

## Stack Usage and Object Footprint Highlights

| Function / Object | `float32 -Os` | `float64 -Os` | Notes |
| :--- | :---: | :---: | :--- |
| `att_madgwick_update_9dof` (`att_madgwick.c:312`) | `240 B` | `384 B` | Highest single frame in both precisions |
| `obs_ekf_update_scalar` (`obs_ekf.c:522`) | `192 B` | `304 B` | Single frame (inlines `obs_ekf_potter_update` and `obs_ekf_potter_stage_commit`) |
| `obs_ekf_predict` (`obs_ekf.c:371`) | `176 B` | `224 B` | Single frame; calls `givens_zero_entry` (`96 B`), chain total `272 B` (`f32`) / `320 B` (`f64`) |
| `givens_zero_entry` (`obs_ekf.c:58`) | `96 B` | `96 B` | Leaf helper inside `obs_ekf_predict` |
| `sim_bridge_run_attitude` (`sim_bridge.c:393`) | n/a (gated) | `240 B` | Built when `TEMSYS_ENABLE_DYNAMIC_ALLOC=ON` |
| `obs_kalman_update_delayed` (`obs_kalman.c:587`) | `160 B` | `208 B` | Single frame |
| `obs_ekf.c.o` (`.text + .rodata` / `.bss`) | `3,852 B` / `0 B` | `4,213 B` / `0 B` | Zero `.data`, zero `.bss` |
| `obs_kalman.c.o` (`.text + .rodata` / `.bss`) | `4,219 B` / `0 B` | `4,957 B` / `0 B` | Zero `.data`, zero `.bss` |

---

## Active Findings (Stage 0)

### `AUD-005` (`S3` — Medium, Open) — Residual Alignment Padding Across Public and Internal Structs

* **Location:** `76 / 110` structs in `float32` static and `86 / 115` structs in `float64` dynamic (`GDB ptype /o`)
* **Criterion Violated:** `D5` memory layout efficiency
* **Observed Evidence:** `obs_ekf_config_t` now has `0 B` padding in `f64` (`64 B`) and `4 B` (`7.14%`) in `f32` (`56 B`). Residual alignment padding remains up to `37.5%` in `att_madgwick_axis_rule_t` (`3 B / 8 B`), `29.2%` in `sig_utils_unwrap_t` (`7 B / 24 B`), `25.0%` in `sig_utils_voter_config_t` (`4 B / 16 B` `f64`), `18.8%` in `sig_spectral_rfft_t` (`6 B / 32 B`), and `12.5%` in `ctrl_autotune_result_t` (`7 B / 56 B` `f32`).

### `AUD-009` (`S4` — Informational, Open) — Exact Floating-Point Equality Comparisons (`-Wfloat-equal`)

* **Location:** 35 sites across 12 C source files (`M02_static_f32_ultrastrict`)
* **Criterion Violated:** `D2` / `D6` floating-point sentinel hygiene
* **Observed Evidence:** 35 exact comparisons against `0.0` (`==`) overload disabled/default flags onto literal zero across `ctrl_pid.c` (10), `ctrl_imc.c` (6), `ctrl_autotune.c` (4), `sim_plant.c` (3), `ctrl_leadlag.c` (2), `ctrl_onoff.c` (2), `ctrl_ramp.c` (2), `flt_biquad.c` (2), `att_madgwick.c` (1), `obs_kalman.c` (1), `sim_metrics.c` (1), and `sim_sensor.c` (1).

---

## Verified Resolutions in Stage 0

* **Resolved Since `ff75ed9`:** `AUD-030` (`obs_ekf_predict` call-chain stack reduced from `688 B` to `320 B` in `f64 -Os` and `272 B` in `f32 -Os` by moving `work[36]` into `obs_ekf_storage_t` and removing `TEMSYS_NOINLINE`) and `AUD-034` (`g_bridge_ws` removed; `temsys_studio` gated on `TEMSYS_ENABLE_DYNAMIC_ALLOC` and documented in `docs/dev/abi-bridge.md` and `docs/user/build-options.md`).
* **Resolved Previously in v0.7.0:** `AUD-001`, `AUD-002`, `AUD-003`, `AUD-004`, `AUD-006`, `AUD-007`, `AUD-008`, and `AUD-031`.

---

## Limitations

Execution results reflect host-based simulation and laboratory verification rather than physical target hardware. Optional third-party analyzers and cross-compilers (`clang`, `clang-tidy`, `cppcheck`, `scan-build`, `pahole`, and `arm-none-eabi-gcc`) were not installed on the verification host.
