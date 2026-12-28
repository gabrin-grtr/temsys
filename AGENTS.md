# Agent Guidelines

Instructions for coding agents maintaining or extending the Temsys repository.

## Repository Layout

* `core/include/`: shared configuration, types, fault flags, platform hooks, and attitude math
* `sig_*`: stateless conditioning, online statistics, voting, event detection, and spectral analysis
* `flt_*`: causal sample-by-sample filters
* `obs_*`: state observers with separated predict and update steps
* `att_*`: 3D orientation estimators outputting quaternions and Euler angles
* `ctrl_*`: controllers, compensators, and setpoint profile generators
* `sim/`: host-only simulation, metrics, recursive least squares, and C ABI bridge
* `docs/user/`: consumer documentation
* `docs/dev/`: maintainer documentation

## Mandatory Rules

* Use only the registered prefixes: `sig`, `flt`, `obs`, `att`, `ctrl`, and `sim`.
* Keep default builds free of dynamic allocation. Use caller-owned storage and flat buffers.
* Return `temsys_status_t` from every public function and guard optional runtime checks with `TEMSYS_ENABLE_SAFETY_CHECKS`.
* Guard optional read-only diagnostic getters with `TEMSYS_ENABLE_DIAGNOSTICS`.
* Use `temsys_real_t` and `TEMSYS_*` math macros instead of raw `float` or `double`.
* Place unit comments next to every `*_BUFFER_SIZE` macro specifying element count or bytes.
* Keep public API signatures documented in `.h` files for Doxygen. Do not duplicate full signatures in Markdown.
* Do not use LaTeX syntax in GitHub release notes.

## Verification Commands

Static float build with sanitizers:

```bash
cmake -S . -B build-static -DTEMSYS_BUILD_SIM=ON -DTEMSYS_ENABLE_SANITIZERS=ON -DTEMSYS_STRICT_WARNINGS=ON -DTEMSYS_ENABLE_DYNAMIC_ALLOC=OFF -DTEMSYS_USE_DOUBLE=OFF
cmake --build build-static -j
ctest --test-dir build-static --output-on-failure
```

Dynamic double build with sanitizers:

```bash
cmake -S . -B build-dynamic -DTEMSYS_BUILD_SIM=ON -DTEMSYS_ENABLE_SANITIZERS=ON -DTEMSYS_STRICT_WARNINGS=ON -DTEMSYS_ENABLE_DYNAMIC_ALLOC=ON -DTEMSYS_USE_DOUBLE=ON
cmake --build build-dynamic -j
ctest --test-dir build-dynamic --output-on-failure
```

Stripped build with link-time optimization:

```bash
cmake -S . -B build-min -DTEMSYS_BUILD_SIM=OFF -DTEMSYS_ENABLE_SANITIZERS=OFF -DTEMSYS_STRICT_WARNINGS=ON -DTEMSYS_ENABLE_SAFETY_CHECKS=OFF -DTEMSYS_ENABLE_DIAGNOSTICS=OFF -DTEMSYS_ENABLE_LTO=ON -DBUILD_TESTING=OFF
cmake --build build-min -j
```
