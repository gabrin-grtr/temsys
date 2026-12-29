# ABI Bridge

`sim/src/sim_bridge.c` builds the shared library `temsys_studio` with a flat C ABI for external host runners and analysis tools when both `TEMSYS_BUILD_SIM` and `TEMSYS_ENABLE_DYNAMIC_ALLOC` are enabled.

## Contract Principles

* All public bridge structs use fixed-width integers (`int32_t`, `uint32_t`) and `double` regardless of `TEMSYS_USE_DOUBLE`.
* No internal handles or opaque structs cross the shared library boundary.
* Callers query `sim_bridge_abi_version()` at load time to verify binary compatibility before invoking simulation functions.

## Versioning Rule

Increment the return value of `sim_bridge_abi_version()` whenever a bridge struct layout changes, a field is reordered or removed, or a function signature changes.
