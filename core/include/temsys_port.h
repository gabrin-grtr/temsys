/**
 * @file temsys_port.h
 * @brief Platform hooks for fault notification and microsecond timing.
 *
 * Defaults to no-ops. Target ports may override these definitions.
 */

#pragma once

#include "temsys_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#if defined(__GNUC__) || defined(__clang__)
#define TEMSYS_LIKELY(x)   __builtin_expect(!!(x), 1)
#define TEMSYS_UNLIKELY(x) __builtin_expect(!!(x), 0)
#define TEMSYS_NOINLINE    __attribute__((noinline))
#else
#define TEMSYS_LIKELY(x)   (x)
#define TEMSYS_UNLIKELY(x) (x)
#define TEMSYS_NOINLINE
#endif

/* Called when a module enters a fault or safe state. */
static inline void temsys_port_notify_fault(const char *module_tag, temsys_fault_flags_t flags)
{
    (void)module_tag;
    (void)flags;
}

/* Returns a monotonic timestamp in microseconds, or 0 when unimplemented. */
static inline uint64_t temsys_port_timestamp_us(void)
{
    return 0ULL;
}

#ifdef __cplusplus
}
#endif
