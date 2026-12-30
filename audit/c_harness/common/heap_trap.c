#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

extern void *__real_malloc(size_t size);
extern void *__real_calloc(size_t nmemb, size_t size);
extern void *__real_realloc(void *ptr, size_t size);
extern void __real_free(void *ptr);

static volatile int g_trap_armed = 0;
static volatile uint64_t g_trap_hits = 0ULL;

void audit_heap_trap_arm(void)
{
    g_trap_armed = 1;
}

void audit_heap_trap_disarm(void)
{
    g_trap_armed = 0;
}

uint64_t audit_heap_trap_count(void)
{
    return g_trap_hits;
}

static void heap_violation(const char *fn, size_t size)
{
    g_trap_hits++;
    fprintf(stderr, "[HEAP-TRAP] Forbidden dynamic allocation in static profile: %s(%zu)\n", fn, size);
    abort();
}

void *__wrap_malloc(size_t size)
{
    if (g_trap_armed) {
        heap_violation("malloc", size);
    }
    return __real_malloc(size);
}

void *__wrap_calloc(size_t nmemb, size_t size)
{
    if (g_trap_armed) {
        heap_violation("calloc", nmemb * size);
    }
    return __real_calloc(nmemb, size);
}

void *__wrap_realloc(void *ptr, size_t size)
{
    if (g_trap_armed) {
        heap_violation("realloc", size);
    }
    return __real_realloc(ptr, size);
}

void __wrap_free(void *ptr)
{
    if (g_trap_armed && ptr != NULL) {
        heap_violation("free", 0u);
    }
    __real_free(ptr);
}
