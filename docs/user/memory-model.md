# Memory Model

Temsys uses static storage provided by the caller by default.

## Storage Components

Every stateful module separates control metadata from resizable working arrays:

1. A caller-owned storage object such as `ctrl_pid_storage_t` holding instance metadata and pointers (fields are internal and must not be accessed directly).
2. A flat `temsys_real_t` working array sized by the module macro, such as `CTRL_PID_BUFFER_SIZE(dim)`.

Buffer size macros report **element counts of `temsys_real_t`**. Storage size macros named `*_STORAGE_BYTES` evaluate to `sizeof(<module>_storage_t)` in bytes.

## Lifetime Rules

* Storage objects and working arrays passed to `*_init()` must remain valid until `*_deinit()` returns.
* Handles returned by `*_init()` point inside the caller storage object and must not be freed with `free()`.
* Calling `*_reset()` clears internal state and fault flags without requiring re-initialization.

## Optional Heap Allocation

Modules that implement `*_create()` and `*_destroy()` expose them only when `TEMSYS_ENABLE_DYNAMIC_ALLOC` is set to `1`. Instances created dynamically must be released with the matching `*_destroy()` function.
