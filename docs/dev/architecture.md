# Architecture

Temsys is organized into independent static libraries linked against a single header-only `core/` target.

## Dependency Layers

```mermaid
flowchart TD
    Core[core]
    Sig[sig_*]
    Flt[flt_*]
    Obs[obs_*]
    Att[att_*]
    Ctrl[ctrl_*]
    Sim[sim]
    Bridge[temsys_studio]

    Core --> Sig
    Core --> Flt
    Core --> Obs
    Core --> Att
    Core --> Ctrl
    Core --> Sim
    Sig --> Bridge
    Flt --> Bridge
    Att --> Bridge
    Ctrl --> Bridge
    Sim --> Bridge
```

No algorithm module depends on another algorithm module. Only `core/include/` headers are shared across families.

## Instance Memory Layout

Opaque storage structs wrap a byte array aligned via a union of `void *`, `temsys_real_t`, and `uint64_t`. Every `.c` file verifies capacity at compile time with `TEMSYS_STATIC_ASSERT`.

Multi-channel modules partition a single caller-supplied flat `temsys_real_t` buffer into contiguous per-channel slices during `*_init()`, avoiding separate heap allocations and keeping working arrays adjacent in memory.
