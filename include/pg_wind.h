/*
 * Wind estimation from GPS velocity (circle fit).
 *
 * At constant airspeed v_a the ground velocity is
 * g = w + v_a (cos psi, sin psi): while turning, g traces a circle with center
 * w (the wind) and radius v_a, which is fitted by least squares.
 *
 * The parafoil has to turn: in straight flight the circle is undetermined and
 * the last estimate is kept.
 */
#ifndef PG_WIND_H
#define PG_WIND_H

#include <stdbool.h>

#include "pg_types.h"

typedef struct {
    float forget;     /* forgetting factor per sample, 0 < forget <= 1 (0.98 at 5 Hz: ~10 s) */
    float min_spread; /* minimum spread of the samples to accept a fit [m/s] */

    /* Weighted sums of the samples (q = n^2 + e^2) */
    float sw, sn, se, snn, sne, see, sq, snq, seq;

    /* Result */
    bool valid;     /* an estimate is available */
    pg_vec2 wind;   /* [m/s] */
    float airspeed; /* [m/s] */
} pg_wind_estimator;

void pg_wind_init(pg_wind_estimator *w, float forget, float min_spread);

/* Adds a ground velocity sample [m/s], e.g. from GPS. Returns true if it
 * updated the estimate. */
bool pg_wind_update(pg_wind_estimator *w, pg_vec2 ground_vel);

#endif /* PG_WIND_H */
