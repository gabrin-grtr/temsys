/**
 * @file temsys_types.h
 * @brief Shared status codes, numeric types, fault flags, and math helpers.
 *
 * Public APIs return temsys_status_t, where TEMSYS_OK is 0 and negative values
 * indicate errors. The temsys_real_t alias selects float by default or double
 * when TEMSYS_USE_DOUBLE is 1. Fault flags persist in a bitmask until cleared.
 */

#pragma once

#include "temsys_config.h"
#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include <float.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Scalar type selected by TEMSYS_USE_DOUBLE: 0 for float, 1 for double. */
#if TEMSYS_USE_DOUBLE
typedef double temsys_real_t;
#define TEMSYS_REAL_EPSILON DBL_EPSILON
#define TEMSYS_REAL_MAX     DBL_MAX
#define TEMSYS_SQRT(x)      sqrt(x)
#define TEMSYS_FABS(x)      fabs(x)
#define TEMSYS_FMIN(a, b)   fmin((a), (b))
#define TEMSYS_FMAX(a, b)   fmax((a), (b))
#define TEMSYS_SIN(x)       sin(x)
#define TEMSYS_COS(x)       cos(x)
#define TEMSYS_ATAN2(y, x)  atan2((y), (x))
#define TEMSYS_ASIN(x)      asin(x)
#define TEMSYS_EXP(x)       exp(x)
#define TEMSYS_LOG(x)       log(x)
#define TEMSYS_ROUND(x)     round(x)
#define TEMSYS_FMOD(x, y)   fmod((x), (y))
#define TEMSYS_PI           3.14159265358979323846
#define TEMSYS_TWO_PI       6.28318530717958647692
#else
typedef float temsys_real_t;
#define TEMSYS_REAL_EPSILON FLT_EPSILON
#define TEMSYS_REAL_MAX     FLT_MAX
#define TEMSYS_SQRT(x)      sqrtf(x)
#define TEMSYS_FABS(x)      fabsf(x)
#define TEMSYS_FMIN(a, b)   fminf((a), (b))
#define TEMSYS_FMAX(a, b)   fmaxf((a), (b))
#define TEMSYS_SIN(x)       sinf(x)
#define TEMSYS_COS(x)       cosf(x)
#define TEMSYS_ATAN2(y, x)  atan2f((y), (x))
#define TEMSYS_ASIN(x)      asinf(x)
#define TEMSYS_EXP(x)       expf(x)
#define TEMSYS_LOG(x)       logf(x)
#define TEMSYS_ROUND(x)     roundf(x)
#define TEMSYS_FMOD(x, y)   fmodf((x), (y))
#define TEMSYS_PI           3.14159265358979323846f
#define TEMSYS_TWO_PI       6.28318530717958647692f
#endif

#define TEMSYS_ISFINITE(x) isfinite(x)

static inline temsys_real_t temsys_clamp(temsys_real_t x, temsys_real_t lo, temsys_real_t hi)
{
    if (x < lo) {
        return lo;
    }
    if (x > hi) {
        return hi;
    }
    return x;
}

#define TEMSYS_CLAMP(x, lo, hi) temsys_clamp((x), (lo), (hi))

#if defined(__STDC_VERSION__) && (__STDC_VERSION__ >= 201112L)
#define TEMSYS_STATIC_ASSERT(cond, name) _Static_assert((cond), #name)
#else
#define TEMSYS_STATIC_ASSERT(cond, name) typedef char temsys_static_assert_##name[(cond) ? 1 : -1]
#endif

typedef enum {
    TEMSYS_OK = 0,
    TEMSYS_ERR_INVALID_ARG = -1,
    TEMSYS_ERR_INVALID_STATE = -2,
    TEMSYS_ERR_NO_MEM = -3,
    TEMSYS_ERR_NON_FINITE = -4,
    TEMSYS_ERR_FAULT_ACTIVE = -5,
    TEMSYS_ERR_NOT_SUPPORTED = -6
} temsys_status_t;

typedef uint32_t temsys_fault_flags_t;

#define TEMSYS_FAULT_NONE             ((temsys_fault_flags_t)0u)
#define TEMSYS_FAULT_NON_FINITE_INPUT ((temsys_fault_flags_t)(1u << 0))
#define TEMSYS_FAULT_SATURATED        ((temsys_fault_flags_t)(1u << 1))
#define TEMSYS_FAULT_RATE_LIMITED     ((temsys_fault_flags_t)(1u << 2))
#define TEMSYS_FAULT_SAFE_STATE       ((temsys_fault_flags_t)(1u << 3))
#define TEMSYS_FAULT_STALE_SAMPLE     ((temsys_fault_flags_t)(1u << 4))
#define TEMSYS_FAULT_OUT_OF_RANGE     ((temsys_fault_flags_t)(1u << 5))

#ifdef __cplusplus
}
#endif
