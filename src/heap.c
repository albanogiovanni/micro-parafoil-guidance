/*
 * Counting malloc/calloc/free for QOCO and AMD (see qoco/PATCHES.md).
 * The counters are the only global state of the library.
 */
#include <stdlib.h>
#include <string.h>

#include "pg_heap.h"

/* Stores the block size in front of it; the union keeps the alignment. */
typedef union {
    size_t size;
    double align_double;
    long long align_long_long;
    void *align_pointer;
} block_header;

static size_t heap_in_use = 0;
static size_t heap_peak = 0;

void *qoco_custom_malloc(size_t size);
void *qoco_custom_calloc(size_t count, size_t size);
void qoco_custom_free(void *ptr);

void *qoco_custom_malloc(size_t size)
{
    block_header *block = malloc(sizeof(block_header) + size);
    if (block == NULL) {
        return NULL;
    }
    block->size = size;
    heap_in_use += size;
    if (heap_in_use > heap_peak) {
        heap_peak = heap_in_use;
    }
    return block + 1;
}

void *qoco_custom_calloc(size_t count, size_t size)
{
    if (size != 0 && count > (size_t)-1 / size) {
        return NULL; /* count * size overflows */
    }
    void *ptr = qoco_custom_malloc(count * size);
    if (ptr != NULL) {
        memset(ptr, 0, count * size);
    }
    return ptr;
}

void qoco_custom_free(void *ptr)
{
    if (ptr == NULL) {
        return;
    }
    block_header *block = (block_header *)ptr - 1;
    heap_in_use -= block->size;
    free(block);
}

size_t pg_heap_in_use(void) { return heap_in_use; }

size_t pg_heap_peak(void) { return heap_peak; }

void pg_heap_reset_peak(void) { heap_peak = heap_in_use; }
