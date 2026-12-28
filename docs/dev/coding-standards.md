# Coding Standards

## Language Subset

* Target ISO C99. Keep compiler extensions inside `core/include/temsys_port.h`.
* Compile cleanly under `-Wall -Wextra -Werror -Wpedantic -Wshadow -Wconversion -Wdouble-promotion -Wstrict-prototypes`.
* Use `temsys_real_t` and `TEMSYS_*` math macros so modules work identically under `float` and `double`.

## Memory and Errors

* Perform zero heap allocation in default builds (`TEMSYS_ENABLE_DYNAMIC_ALLOC=0`).
* Validate pointers, dimensions, and finite parameters in `*_init()`.
* Return `temsys_status_t` from stateful module API functions. Inline helpers and the `sim_bridge` C ABI return direct values or fixed-width codes.
* Specify whether each `*_BUFFER_SIZE` macro counts elements or bytes.
* Guard runtime non-finite, range, and stale-sample checks with `TEMSYS_ENABLE_SAFETY_CHECKS`.
* Guard optional read-only diagnostic getters with `TEMSYS_ENABLE_DIAGNOSTICS`.

## Performance

* Precompute time-invariant coefficients during `*_init()` rather than inside sample loops.
