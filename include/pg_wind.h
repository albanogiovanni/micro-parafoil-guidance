/*
 * Estimación del viento con la velocidad del GPS (ajuste de círculo).
 *
 * Volando con velocidad respecto del aire v_a constante, la velocidad
 * respecto del suelo es g = w + v_a (cos psi, sin psi): al girar, los
 * vectores g dibujan un círculo de centro w (el viento) y radio v_a. Ese
 * círculo se ajusta por mínimos cuadrados.
 *
 * Solo hace falta la velocidad del GPS, pero el parafoil tiene que girar: en
 * vuelo recto el círculo no queda determinado y se conserva el último valor.
 * La guía usa este viento como constante para todas las alturas más bajas.
 */
#ifndef PG_WIND_H
#define PG_WIND_H

#include <stdbool.h>

#include "pg_types.h"

typedef struct {
    float forget;     /* olvido por muestra, 0 < forget <= 1 (0.98 a 5 Hz: memoria de ~10 s) */
    float min_spread; /* dispersión mínima de las muestras para aceptar el ajuste [m/s] */

    /* Sumas ponderadas de las muestras (q = n^2 + e^2) */
    float sw, sn, se, snn, sne, see, sq, snq, seq;

    /* Resultado */
    bool valid;     /* ya hay un estimado */
    pg_vec2 wind;   /* viento [m/s] */
    float airspeed; /* velocidad respecto del aire [m/s] */
} pg_wind_estimator;

void pg_wind_init(pg_wind_estimator *w, float forget, float min_spread);

/* Agrega una velocidad respecto del suelo [m/s] (por ejemplo, del GPS).
 * Devuelve true si el estimado se actualizó con esta muestra. */
bool pg_wind_update(pg_wind_estimator *w, pg_vec2 ground_vel);

#endif /* PG_WIND_H */
