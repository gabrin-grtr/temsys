# Memory Model

Temsys uses caller-allocated static storage by default so memory usage is known at link time and no heap allocator is required.

## Storage Components

Every stateful module separates control metadata from resizable working arrays:

1. An opaque storage object such as `ctrl_pid_storage_t` that holds instance metadata and pointers.
2. A flat `temsys_real_t` working array sized by the module macro, such as `CTRL_PID_BUFFER_SIZE(dim)`.

Buffer size macros always report **element counts of `temsys_real_t`**, never byte counts. Storage size macros named `*_STORAGE_BYTES` report bytes.

## Lifetime Rules

* Storage objects and working arrays passed to `*_init()` must remain valid until `*_deinit()` returns.
* Handles returned by `*_init()` point inside the caller storage object and must not be freed with `free()`.
* Calling `*_reset()` clears internal state and fault flags without requiring re-initialization.

## Optional Heap Allocation

Modules that implement `*_create()` and `*_destroy()` expose them only when `TEMSYS_ENABLE_DYNAMIC_ALLOC` is set to `1`. Instances created dynamically must be released with the matching `*_destroy()` function.
