/*
 * Configuración en tiempo de compilación.
 *
 * Todos los arrays tienen tamaño fijo para no usar memoria dinámica en
 * nuestro código. Se pueden cambiar al compilar, por ejemplo -DPG_N=21.
 */
#ifndef PG_CONFIG_H
#define PG_CONFIG_H

/* Número de nodos de la malla temporal (Sec. 3.1.2 del paper: N = 31). */
#ifndef PG_N
#define PG_N 31
#endif

/* Máximo de iteraciones SCP que se pueden pedir (Tabla 2: 50). */
#ifndef PG_MAX_ITER
#define PG_MAX_ITER 50
#endif

#if PG_N < 4
#error "PG_N debe ser al menos 4"
#endif

#endif /* PG_CONFIG_H */
