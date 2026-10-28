/* Armado del SOCP de una iteración (uso interno). */
#ifndef PG_SOCP_BUILD_H
#define PG_SOCP_BUILD_H

#include "pg_guidance.h"

/* Columna (índice en z) de cada variable del SOCP. */
#define PG_COL_U(j, c) (2 * ((j) - 1) + (c)) /* u_j, j = 1..N-1, componente c: 0 = n, 1 = e */
#define PG_COL_EPS (2 * PG_N - 2)
#define PG_COL_T (2 * PG_N - 1)
#define PG_COL_X(j, c) (2 * PG_N + 2 * ((j) - 1) + (c)) /* x_j, j = 1..N-1 */

/* Llena P, c, A, b, G, h y q para la etapa actual (g->stage) a partir de
 * x0, u0, dt, v, w, final_dir y ubar. */
void pg_socp_fill(pg_guidance *g);

/* Copia la solución z de QOCO a g->u y g->eps, en unidades físicas. */
void pg_socp_read_solution(pg_guidance *g, const float *z);

#endif /* PG_SOCP_BUILD_H */
