#include "qoco_iters.h"

#include "qoco.h"

int qoco_iters_last(const pg_guidance *g)
{
    return (int)((const QOCOSolver *)g->solver)->sol->iters;
}
