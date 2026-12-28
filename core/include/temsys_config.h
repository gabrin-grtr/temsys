/**
 * @file temsys_config.h
 * @brief Compile-time configuration and platform detection.
 */

#pragma once

#define TEMSYS_VERSION_MAJOR 0
#define TEMSYS_VERSION_MINOR 5
#define TEMSYS_VERSION_PATCH 0

/* Enable optional heap allocation (<mod>_create / <mod>_destroy). */
#ifndef TEMSYS_ENABLE_DYNAMIC_ALLOC
#define TEMSYS_ENABLE_DYNAMIC_ALLOC 0
#endif

/* Floating-point precision: 0 = float, 1 = double. */
#ifndef TEMSYS_USE_DOUBLE
#define TEMSYS_USE_DOUBLE 0
#endif

/* Compile-time runtime safety checks (NaN/Inf, range, stale-sample). */
#ifndef TEMSYS_ENABLE_SAFETY_CHECKS
#define TEMSYS_ENABLE_SAFETY_CHECKS 1
#endif

/* Compile-time non-essential telemetry/diagnostic getters. */
#ifndef TEMSYS_ENABLE_DIAGNOSTICS
#define TEMSYS_ENABLE_DIAGNOSTICS 1
#endif

/* Target platform detection (override via compiler -D flags). */
#if !defined(TEMSYS_PLATFORM_GENERIC_C99) && !defined(TEMSYS_PLATFORM_ESP_IDF) && \
    !defined(TEMSYS_PLATFORM_STM32) && !defined(TEMSYS_PLATFORM_RP2XXX)
    #if defined(ESP_PLATFORM)
        #define TEMSYS_PLATFORM_ESP_IDF 1
    #elif defined(USE_HAL_DRIVER) || defined(STM32F4) || defined(STM32H7) || defined(STM32G4)
        #define TEMSYS_PLATFORM_STM32 1
    #elif defined(PICO_BOARD) || defined(LIB_PICO_STDLIB)
        #define TEMSYS_PLATFORM_RP2XXX 1
    #else
        #define TEMSYS_PLATFORM_GENERIC_C99 1
    #endif
#endif
