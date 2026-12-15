/*
 * Circle fit for wind estimation (Kåsa method).
 *
 * Each sample g = (n, e) satisfies ||g - w||^2 = v_a^2, i.e.
 *     n^2 + e^2 = 2 n w_n + 2 e w_e + c,   with c = v_a^2 - ||w||^2,
 * which is linear in (w_n, w_e, c). Subtracting the sample mean removes c and
 * leaves a 2x2 system with the covariance of the samples:
 *     [Cnn Cne; Cne Cee] * 2w = [Cnq; Ceq]
 * The smallest eigenvalue of the covariance is the spread of the samples in
 * their narrowest direction: zero in straight flight.
 */
#include <math.h>

#include "pg_wind.h"

void pg_wind_init(pg_wind_estimator *w, float forget, float min_spread)
{
    w->forget = forget;
    w->min_spread = min_spread;
    w->sw = w->sn = w->se = w->snn = w->sne = w->see = w->sq = w->snq = w->seq = 0.0f;
    w->valid = false;
    w->wind.n = 0.0f;
    w->wind.e = 0.0f;
    w->airspeed = 0.0f;
}

bool pg_wind_update(pg_wind_estimator *w, pg_vec2 g)
{
    /* Sums with exponential forgetting. */
    const float f = w->forget;
    const float q = g.n * g.n + g.e * g.e;
    w->sw = f * w->sw + 1.0f;
    w->sn = f * w->sn + g.n;
    w->se = f * w->se + g.e;
    w->snn = f * w->snn + g.n * g.n;
    w->sne = f * w->sne + g.n * g.e;
    w->see = f * w->see + g.e * g.e;
    w->sq = f * w->sq + q;
    w->snq = f * w->snq + g.n * q;
    w->seq = f * w->seq + g.e * q;
    if (w->sw < 3.0f) {
        return false; /* a circle needs at least 3 points */
    }

    /* Means and covariances */
    const float mn = w->sn / w->sw, me = w->se / w->sw, mq = w->sq / w->sw;
    const float cnn = w->snn / w->sw - mn * mn;
    const float cne = w->sne / w->sw - mn * me;
    const float cee = w->see / w->sw - me * me;
    const float cnq = w->snq / w->sw - mn * mq;
    const float ceq = w->seq / w->sw - me * mq;

    /* Spread in the narrowest direction (smallest eigenvalue). */
    const float half_trace = 0.5f * (cnn + cee);
    const float det = cnn * cee - cne * cne;
    const float lambda_min = half_trace - sqrtf(fmaxf(half_trace * half_trace - det, 0.0f));
    if (lambda_min < w->min_spread * w->min_spread || det <= 0.0f) {
        return false; /* not enough heading variety: keep the last estimate */
    }

    /* Solve [cnn cne; cne cee] * 2w = [cnq; ceq] */
    const float wn = 0.5f * (cee * cnq - cne * ceq) / det;
    const float we = 0.5f * (cnn * ceq - cne * cnq) / det;
    const float c = mq - 2.0f * (mn * wn + me * we);
    const float va2 = c + wn * wn + we * we;
    if (!(va2 > 0.0f)) {
        return false;
    }
    w->wind.n = wn;
    w->wind.e = we;
    w->airspeed = sqrtf(va2);
    w->valid = true;
    return true;
}
