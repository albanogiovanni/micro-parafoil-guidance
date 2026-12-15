/*
 * Compile-time configuration. Both values set struct sizes: the library and
 * the program that links it must use the same -DPG_N and -DPG_MAX_ITER.
 */
#ifndef PG_CONFIG_H
#define PG_CONFIG_H

/* Trajectory nodes (paper Sec. 3.1.2: N = 31). */
#ifndef PG_N
#define PG_N 31
#endif

/* Upper bound for pg_params.max_iter (Table 2: 50). */
#ifndef PG_MAX_ITER
#define PG_MAX_ITER 50
#endif

#if PG_N < 4
#error "PG_N must be at least 4"
#endif

#endif /* PG_CONFIG_H */
