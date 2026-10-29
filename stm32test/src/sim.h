/*
 * Simulador del vuelo (la "planta"): vehículo, viento y GPS.
 *
 * Modelo cinemático, un poco más duro que el que supone la guía:
 *   - velocidad y descenso cambian con la densidad (Ec. 6) y con el freno
 *     simétrico;
 *   - la tasa de giro sigue al freno asimétrico con un retardo de primer orden;
 *   - viento con cizalladura (cambia con la altura) y ráfagas (Gauss-Markov);
 *   - GPS con período, ruido en posición, velocidad y altura.
 */
#ifndef SIM_H
#define SIM_H

#include <stdint.h>

#include "pg_types.h"

typedef struct {
    const char *name;

    /* Liberación */
    pg_vec2 pos0;    /* [m] respecto del blanco */
    float alt0;      /* [m] sobre el blanco */
    float heading0;  /* [rad] */
    float airspeed0; /* a alt0 [m/s] */
    float sink0;     /* a alt0 [m/s] */

    /* Vehículo real */
    float turn_rate_max; /* con brake_asym = 1 [rad/s] */
    float turn_tau;      /* retardo del giro [s] */

    /* Viento: hacia dónde va el aire. A la altura z vale
     * wind0 * (1 - shear * (1 - z/alt0)) + ráfaga. */
    pg_vec2 wind0; /* [m/s] a alt0 */
    float shear;   /* 0 = igual en todas las alturas; 0.4 = 40 % menos en el suelo */
    float gust_sigma, gust_tau; /* [m/s], [s] */

    /* GPS */
    float gps_hz;
    float gps_pos_sigma, gps_vel_sigma, gps_alt_sigma;
} scenario;

typedef struct {
    float t;      /* [s] desde la liberación */
    pg_vec2 pos;  /* [m] */
    float alt;    /* [m] */
    float psi;    /* rumbo respecto del aire [rad] */
    float rate;   /* tasa de giro actual [rad/s] */
    pg_vec2 gust; /* [m/s] */
    pg_vec2 wind; /* viento total en este instante [m/s] */
    pg_vec2 vel;  /* velocidad respecto del suelo [m/s] */
    float sink;   /* [m/s] */
    uint32_t rng;
} sim_state;

typedef struct {
    pg_vec2 pos;   /* [m] (el GPS ya convertido a N/E respecto del blanco) */
    float alt;     /* [m] */
    pg_vec2 vel;   /* respecto del suelo [m/s] */
    float vel_down; /* [m/s] */
} gps_fix;

void sim_init(sim_state *s, const scenario *sc, uint32_t seed);

/* Avanza dt segundos con los frenos dados. */
void sim_step(sim_state *s, const scenario *sc, float brake_asym, float brake_sym, float dt);

void sim_gps(sim_state *s, const scenario *sc, gps_fix *out);

/* Viento sin ráfaga a la altura z (lo que mediría un buen estimador). */
pg_vec2 sim_mean_wind(const scenario *sc, float z);

#endif /* SIM_H */
