/*
 * Memoria dinámica usada. Solo QOCO pide memoria, y solo dentro de
 * pg_guidance_init(). Sirve para saber cuánta RAM necesita cada placa.
 */
#ifndef PG_HEAP_H
#define PG_HEAP_H

#include <stddef.h>

size_t pg_heap_in_use(void); /* bytes reservados ahora */
size_t pg_heap_peak(void);   /* máximo de bytes reservados a la vez */
void pg_heap_reset_peak(void);

#endif /* PG_HEAP_H */
