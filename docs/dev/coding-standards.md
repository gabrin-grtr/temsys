# Coding Standards

## Language Subset

* Target ISO C99. Keep compiler extensions inside `core/include/temsys_port.h`.
* Compile cleanly under `-Wall -Wextra -Werror -Wpedantic -Wshadow -Wconversion`.
* Use `temsys_real_t` and `TEMSYS_*` math macros so modules work identically under `float` and `double`.

## Memory and Errors

* Perform zero heap allocation in default builds (`TEMSYS_ENABLE_DYNAMIC_ALLOC=0`).
* Validate pointers, dimensions, and finite parameters in `*_init()`.
* Return `temsys_status_t` from every public function.
* Guard runtime non-finite, range, and stale-sample checks with `TEMSYS_ENABLE_SAFETY_CHECKS`.
* Guard optional read-only diagnostic getters with `TEMSYS_ENABLE_DIAGNOSTICS`.

## Hot Paths

* Precompute reciprocals such as `1 / dt` and filter coefficients during `*_init()` rather than per sample.
* Mark cold fault branches with `TEMSYS_UNLIKELY()`.
