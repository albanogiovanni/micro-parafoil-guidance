/*
 * In-flight replanning ("closed-loop guidance", paper Sec. 4.2).
 *
 * The paper recommends replanning when the parafoil drifts from the reference
 * but does not say when or how. Here:
 *   - replan every `period` seconds, or earlier if the deviation from the
 *     reference exceeds `max_deviation`;
 *   - with less than `min_time_to_go` seconds left, keep the last plan;
 *   - the new plan is linearized around the previous one (warm start,
 *     Sec. 3.2.4), so it needs few iterations.
 */
#ifndef PG_REPLAN_H
#define PG_REPLAN_H

#include <stdbool.h>

#include "pg_guidance.h"

typedef struct {
    float period;         /* [s] time between replans */
    float max_deviation;  /* [m] replan earlier beyond this distance */
    float min_time_to_go; /* [s] no replanning with less time left */
    int max_iter;         /* maximum SCP iterations per replan */
} pg_replan_params;

void pg_replan_default_params(pg_replan_params *p);

/* True if it is time to replan, at time t_now and position pos. */
bool pg_replan_needed(const pg_replan_params *p, const pg_trajectory *current,
                      float t_now, pg_vec2 pos);

/* Replans from state s at time t_now (same clock as current->t0), starting
 * from the plan current. If at least one iteration succeeds, writes the new
 * plan to out with out->t0 = t_now. Always uses the constant wind s->wind, even
 * if current was planned with a wind profile.
 * Returns PG_CONVERGED, PG_MAX_ITER_REACHED or an error. */
pg_status pg_replan(pg_guidance *g, const pg_replan_params *p, const pg_state *s,
                    const pg_trajectory *current, float t_now, pg_trajectory *out);

#endif /* PG_REPLAN_H */
