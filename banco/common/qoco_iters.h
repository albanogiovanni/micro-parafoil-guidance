/*
 * Iteraciones de QOCO. La API de la librería no las expone: se leen del solver.
 */
#ifndef QOCO_ITERS_H
#define QOCO_ITERS_H

#include "pg_guidance.h"

/* Iteraciones del último SOCP resuelto por pg_guidance_iterate(). */
int qoco_iters_last(const pg_guidance *g);

#endif /* QOCO_ITERS_H */
