/*
 * Ajuste de círculo para estimar el viento (método de Kåsa).
 *
 * Cada muestra g = (n, e) cumple ||g - w||^2 = v_a^2, es decir
 *     n^2 + e^2 = 2 n w_n + 2 e w_e + c,   con c = v_a^2 - ||w||^2,
 * que es lineal en (w_n, w_e, c). Restando el promedio de las muestras
 * desaparece c y queda un sistema de 2x2 con la covarianza de las muestras:
 *     [Cnn Cne; Cne Cee] * 2w = [Cnq; Ceq]
 * La covarianza también dice si hay variedad de rumbos: su autovalor menor es
 * la dispersión de las muestras en la dirección más angosta (cero si vuela recto).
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
    /* Sumas con olvido exponencial: las muestras viejas pesan menos. */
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
        return false; /* hacen falta al menos 3 puntos para un círculo */
    }

    /* Promedios y covarianzas */
    const float mn = w->sn / w->sw, me = w->se / w->sw, mq = w->sq / w->sw;
    const float cnn = w->snn / w->sw - mn * mn;
    const float cne = w->sne / w->sw - mn * me;
    const float cee = w->see / w->sw - me * me;
    const float cnq = w->snq / w->sw - mn * mq;
    const float ceq = w->seq / w->sw - me * mq;

    /* Dispersión en la dirección más angosta (autovalor menor de la covarianza). */
    const float half_trace = 0.5f * (cnn + cee);
    const float det = cnn * cee - cne * cne;
    const float lambda_min = half_trace - sqrtf(fmaxf(half_trace * half_trace - det, 0.0f));
    if (lambda_min < w->min_spread * w->min_spread || det <= 0.0f) {
        return false; /* poca variedad de rumbos: se conserva el último estimado */
    }

    /* Resolver [cnn cne; cne cee] * 2w = [cnq; ceq] */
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
