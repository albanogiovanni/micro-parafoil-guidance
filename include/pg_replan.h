/*
 * Re-planificación en vuelo ("closed-loop guidance", Sec. 4.2 del paper).
 *
 * El paper recomienda recalcular la trayectoria cuando el parafoil se aleja
 * de la referencia, pero no dice cuándo ni cómo. Acá:
 *   - se re-planifica cada `period` segundos, o antes si el desvío respecto
 *     de la referencia supera `max_deviation`;
 *   - si faltan menos de `min_time_to_go` segundos ya no se re-planifica y se
 *     sigue el último plan;
 *   - el plan nuevo arranca linealizando alrededor del anterior (warm start,
 *     Sec. 3.2.4), así necesita pocas iteraciones.
 */
#ifndef PG_REPLAN_H
#define PG_REPLAN_H

#include <stdbool.h>

#include "pg_guidance.h"

typedef struct {
    float period;         /* [s] re-planificar como máximo cada este tiempo */
    float max_deviation;  /* [m] o antes, si el desvío supera esta distancia */
    float min_time_to_go; /* [s] con menos tiempo restante ya no se re-planifica */
    int max_iter;         /* iteraciones SCP como máximo por re-planificación */
} pg_replan_params;

void pg_replan_default_params(pg_replan_params *p);

/* true si conviene re-planificar en el instante t_now estando en pos. */
bool pg_replan_needed(const pg_replan_params *p, const pg_trajectory *current,
                      float t_now, pg_vec2 pos);

/* Re-planifica desde el estado s en el instante t_now (mismo reloj que
 * current->t0), usando current como punto de partida. Si hubo al menos una
 * iteración válida escribe el plan nuevo en out (con out->t0 = t_now).
 * Devuelve PG_CONVERGED, PG_MAX_ITER_REACHED o un error. */
pg_status pg_replan(pg_guidance *g, const pg_replan_params *p, const pg_state *s,
                    const pg_trajectory *current, float t_now, pg_trajectory *out);

#endif /* PG_REPLAN_H */
