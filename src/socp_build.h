/* Builds the SOCP of one iteration (internal). */
#ifndef PG_SOCP_BUILD_H
#define PG_SOCP_BUILD_H

#include "pg_guidance.h"

/* Column (index in z) of each SOCP variable. */
#define PG_COL_U(j, c) (2 * ((j) - 1) + (c)) /* u_j, j = 1..N-1, component c: 0 = n, 1 = e */
#define PG_COL_EPS (2 * PG_N - 2)
#define PG_COL_T (2 * PG_N - 1)
#define PG_COL_X(j, c) (2 * PG_N + 2 * ((j) - 1) + (c)) /* x_j, j = 1..N-1 */

/* Fills P, c, A, b, G, h and q for the current stage (g->stage) from x0, u0,
 * dt, v, w, final_dir and ubar. */
void pg_socp_fill(pg_guidance *g);

/* Copies the QOCO solution z to g->u and g->eps, in physical units. */
void pg_socp_read_solution(pg_guidance *g, const float *z);

#endif /* PG_SOCP_BUILD_H */
