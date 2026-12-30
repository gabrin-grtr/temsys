# Building

## Default Development Build

```bash
cmake -S . -B build
cmake --build build -j
```

## Static Build with Sanitizers

```bash
cmake -S . -B build-static -DTEMSYS_BUILD_SIM=ON -DTEMSYS_ENABLE_SANITIZERS=ON -DTEMSYS_STRICT_WARNINGS=ON -DTEMSYS_ENABLE_DYNAMIC_ALLOC=OFF -DTEMSYS_USE_DOUBLE=OFF
cmake --build build-static -j
ctest --test-dir build-static --output-on-failure
```

## Double-Precision Dynamic Build

```bash
cmake -S . -B build-dynamic -DTEMSYS_BUILD_SIM=ON -DTEMSYS_ENABLE_SANITIZERS=ON -DTEMSYS_STRICT_WARNINGS=ON -DTEMSYS_ENABLE_DYNAMIC_ALLOC=ON -DTEMSYS_USE_DOUBLE=ON
cmake --build build-dynamic -j
ctest --test-dir build-dynamic --output-on-failure
```

## Minimal Stripped Build

```bash
cmake -S . -B build-min -DTEMSYS_BUILD_SIM=OFF -DTEMSYS_ENABLE_SANITIZERS=OFF -DTEMSYS_STRICT_WARNINGS=ON -DTEMSYS_ENABLE_SAFETY_CHECKS=OFF -DTEMSYS_ENABLE_DIAGNOSTICS=OFF -DTEMSYS_ENABLE_LTO=ON -DBUILD_TESTING=OFF
cmake --build build-min -j
```

## Generating API Documentation

```bash
mkdir -p build && doxygen Doxyfile
```
