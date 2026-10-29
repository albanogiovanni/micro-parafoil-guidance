/*
 * Potencia de cálculo: microbenchmarks cortos de las operaciones que más usa
 * la guía (QOCO), para explicar por qué cada placa tarda lo que tarda.
 * Imprime una línea "CPU,prueba,valor,unidad" por prueba.
 */
#ifndef CPU_BENCH_H
#define CPU_BENCH_H

#include <stdbool.h>

/* Usa ~15 KB de heap que libera al terminar: llamarla antes de pg_guidance_init.
 * Devuelve false si no hubo memoria para los buffers. */
bool cpu_bench_run(void);

#endif /* CPU_BENCH_H */
