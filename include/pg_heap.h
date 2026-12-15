/*
 * Heap usage. Only QOCO allocates memory, and only inside pg_guidance_init().
 * Use it to find out how much RAM a target needs.
 */
#ifndef PG_HEAP_H
#define PG_HEAP_H

#include <stddef.h>

size_t pg_heap_in_use(void); /* bytes allocated now */
size_t pg_heap_peak(void);   /* maximum bytes allocated at once */
void pg_heap_reset_peak(void);

#endif /* PG_HEAP_H */
