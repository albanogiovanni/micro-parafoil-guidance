/*
 * Heap usage, to find out how much RAM a target needs. Only QOCO allocates
 * memory, and only inside pg_guidance_init().
 */
#ifndef PG_HEAP_H
#define PG_HEAP_H

#include <stddef.h>

/* Maximum bytes allocated at once. */
size_t pg_heap_peak(void);

#endif /* PG_HEAP_H */
