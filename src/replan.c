/*
 * Re-planificación en vuelo (Sec. 4.2).
 */
#include <math.h>
#include <stddef.h>

#include "pg_atmosphere.h"
#include "pg_replan.h"
#include "pg_trajectory.h"

void pg_replan_default_params(pg_replan_params *p)
{
    p->period = 10.0f;
    p->max_deviation = 30.0f;
    p->min_time_to_go = 15.0f;
    p->max_iter = 15;
}

bool pg_replan_needed(const pg_replan_params *p, const pg_trajectory *current,
                      float t_now, pg_vec2 pos)
{
    float time_to_go = pg_trajectory_end_time(current) - t_now;
    if (time_to_go < p->min_time_to_go) {
        return false; /* final del vuelo: seguir el último plan */
    }
    if (t_now - current->t0 >= p->period) {
        return true;
    }
    pg_reference ref;
    pg_trajectory_sample(current, t_now, &ref);
    return hypotf(pos.n - ref.pos.n, pos.e - ref.pos.e) > p->max_deviation;
}

pg_status pg_replan(pg_guidance *g, const pg_replan_params *p, const pg_state *s,
                    const pg_trajectory *current, float t_now, pg_trajectory *out)
{
    /* Velocidades del plan actual en los nodos del plan nuevo: el paso es el
     * mismo que calculará pg_guidance_start (tiempo restante / (N-1)). */
    float time_to_go = pg_time_to_altitude(&g->params, s->sink_rate, s->altitude, 0.0f);
    float dt = time_to_go / (float)(PG_N - 1);
    pg_vec2 vel[PG_N];
    for (int k = 0; k < PG_N; k++) {
        pg_reference ref;
        pg_trajectory_sample(current, t_now + (float)k * dt, &ref);
        vel[k] = ref.vel_air;
    }

    pg_status st = pg_guidance_start(g, s, NULL, vel);
    for (int i = 0; i < p->max_iter && st == PG_RUNNING; i++) {
        st = pg_guidance_iterate(g);
    }
    if (st == PG_RUNNING) {
        st = PG_MAX_ITER_REACHED; /* se cortó por p->max_iter */
    }
    if (g->iter == 0) {
        return (st == PG_MAX_ITER_REACHED) ? PG_ERROR_INPUT : st; /* ninguna solución nueva */
    }
    pg_guidance_result(g, out);
    out->t0 = t_now;
    return st;
}
