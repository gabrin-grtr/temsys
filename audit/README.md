# Temsys Verification Suite

Verification harness, static analysis scripts, closed-loop plant simulators, mutation runner, and recorded stage reports for the Temsys signal processing, analysis, and control library.

## Layout

* `CMakeLists.txt`: standalone CMake entry point linking Temsys targets under configurable precision, allocation, sanitizer, coverage, and linker heap-trap options.
* `manifest/`: numerical tolerance tiers, embedded memory budgets, quality gates, and build matrix definitions (`criteria.json`, `matrix.json`).
* `static/`: Stage 0 build-matrix, header, DAG, symbol, stack, and DWARF layout runner (`run_stage0.py`), and Stage 4 latency, reproducibility, complexity, and `gcov` coverage runner (`run_stage4.py`).
* `c_harness/`: C verification targets (`stage1_core_calib.c`, `stage2_sig_flt.c`, `stage3_obs_att_ctrl_sil.c`, and `stage4_rt_bench.c`) with shared error accounting (`common/audit_common.h`) and `--wrap=malloc` heap trapping (`common/heap_trap.c`).
* `mutation/`: isolated semantic mutation testing runner (`run_mutation.py`).
* `reports/`: stage verification reports (`stage_0_baseline.md` through `stage_4_rt_quality_mutation.md`) and consolidated assessment (`final_assessment.md`).

## Quick Start

### Stage 0: Build Matrix, Static Analysis, ABI, and Footprint

```bash
python3 audit/static/run_stage0.py \
    --repo-root . \
    --work-dir /tmp/temsys_audit_s0 \
    --out-json /tmp/temsys_audit_s0/stage0_results.json
```

### Stages 1–3: Dynamic Verification (Static `float32` With Heap Trap and Dynamic `float64` With Sanitizers)

The three compiled binaries cover core primitives and calibration (`audit_stage1`), signal processing and discrete filters (`audit_stage2`), and observers, attitude, controllers, and SIL plants (`audit_stage3`).

```bash
cmake -G Ninja -S audit -B /tmp/temsys_audit_f32 \
    -DAUDIT_USE_DOUBLE=OFF -DAUDIT_ENABLE_DYNAMIC_ALLOC=OFF -DAUDIT_WRAP_HEAP=ON -DCMAKE_BUILD_TYPE=Release
cmake --build /tmp/temsys_audit_f32 -j
/tmp/temsys_audit_f32/audit_stage1  # core primitives and harness calibration
/tmp/temsys_audit_f32/audit_stage2  # signal processing and discrete filters
/tmp/temsys_audit_f32/audit_stage3  # observers, attitude, controllers, and SIL

cmake -G Ninja -S audit -B /tmp/temsys_audit_f64 \
    -DAUDIT_USE_DOUBLE=ON -DAUDIT_ENABLE_DYNAMIC_ALLOC=ON -DAUDIT_ENABLE_SANITIZERS=ON -DCMAKE_BUILD_TYPE=Debug
cmake --build /tmp/temsys_audit_f64 -j
/tmp/temsys_audit_f64/audit_stage1  # core primitives and harness calibration
/tmp/temsys_audit_f64/audit_stage2  # signal processing and discrete filters
/tmp/temsys_audit_f64/audit_stage3  # observers, attitude, controllers, and SIL
```

### Stage 4: Latency, Optimization Reproducibility, Complexity, Coverage, and Mutation

```bash
python3 audit/static/run_stage4.py \
    --repo-root . \
    --work-dir /tmp/temsys_audit_s4 \
    --out-json /tmp/temsys_audit_s4/stage4_results.json

python3 audit/mutation/run_mutation.py \
    --repo-root . \
    --work-dir /tmp/temsys_audit_mut \
    --out-json /tmp/temsys_audit_mut/mutation_results.json
```

## Limitations

Execution results reflect host-based simulation and laboratory verification rather than physical target hardware. Optional third-party analyzers and cross-compilers (`clang`, `clang-tidy`, `cppcheck`, `pahole`, `arm-none-eabi-gcc`, `perf`, `valgrind`, and `libtsan`) are used only when present in the host environment.
