/*
 * Trayectoria de referencia: reconstrucción a partir de las velocidades y
 * muestreo en cualquier instante.
 */
#ifndef PG_TRAJECTORY_H
#define PG_TRAJECTORY_H

#include "pg_types.h"

/* Referencia en un instante dado. */
typedef struct {
    pg_vec2 pos;        /* x*(t) [m] */
    pg_vec2 vel_air;    /* u*(t), velocidad respecto del aire [m/s] */
    pg_vec2 vel_ground; /* velocidad respecto del suelo (u* + viento) [m/s] */
    float heading;      /* psi*(t), rumbo respecto del aire [rad] */
    float turn_rate;    /* delta*(t) [rad/s] */
} pg_reference;

/* Completa pos[1..N-1], heading y turn_rate a partir de pos[0], vel,
 * airspeed, wind_disp y dt (Ec. 18 y 11). */
void pg_trajectory_complete(pg_trajectory *tr);

/* Referencia en el instante t (en el reloj de quien llama, igual que t0).
 * Antes del inicio devuelve el nodo 0; después del final, el último nodo. */
void pg_trajectory_sample(const pg_trajectory *tr, float t, pg_reference *ref);

/* Instante del último nodo, es decir, del aterrizaje previsto [s]. */
float pg_trajectory_end_time(const pg_trajectory *tr);

#endif /* PG_TRAJECTORY_H */
