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

Each stateful module defines `struct <mod>_t` inside its header as the concrete backing type for `<mod>_storage_t` (with internal fields hidden from consumer API docs), eliminating type-punning casts and matching exact `float` or `double` RAM requirements at compile time.

Multi-channel modules partition a single flat `temsys_real_t` buffer into contiguous per-channel slices during `*_init()`, keeping working arrays adjacent in memory.
