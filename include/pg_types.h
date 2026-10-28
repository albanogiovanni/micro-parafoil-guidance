/*
 * Tipos comunes.
 *
 * Convenciones (iguales en toda la librería):
 *   - Plano horizontal con origen en el punto de aterrizaje:
 *     n = Norte (x1 del paper), e = Este (x2 del paper).
 *   - Altura z sobre el punto de aterrizaje.
 *   - Rumbo psi medido desde el Norte en sentido horario:
 *     velocidad = v * (cos psi, sin psi).
 *   - Tasa de giro delta = d(psi)/dt, positiva = giro a la derecha.
 *   - Tasa de descenso positiva hacia abajo.
 *   - Unidades SI: m, s, rad, kg/m^3.
 */
#ifndef PG_TYPES_H
#define PG_TYPES_H

#include <stdbool.h>

#include "pg_config.h"

/* Vector horizontal: posición [m], velocidad [m/s] o desplazamiento [m]. */
typedef struct {
    float n; /* Norte */
    float e; /* Este */
} pg_vec2;

typedef enum {
    PG_OK = 0,
    PG_RUNNING,          /* la guía todavía no convergió: llamar de nuevo a pg_guidance_iterate */
    PG_CONVERGED,        /* convergieron las dos etapas del Algoritmo 1 */
    PG_MAX_ITER_REACHED, /* se llegó al máximo de iteraciones; la última solución es usable */
    PG_ERROR_INPUT,      /* parámetros o estado inválidos */
    PG_ERROR_SETUP,      /* QOCO no pudo inicializarse (falta de memoria, datos inválidos) */
    PG_ERROR_SOLVER      /* QOCO falló en esta iteración; se conserva la solución anterior */
} pg_status;

/* Parámetros del modelo y del algoritmo. Valores por defecto: pg_default_params(). */
typedef struct {
    /* Densidad del aire, Ec. 2: rho(z) = ch * (1 - z*cz)^ce */
    float rho_ch; /* [kg/m^3] */
    float rho_cz; /* [1/m] */
    float rho_ce; /* [-] */

    /* Vehículo */
    float turn_rate_max; /* psi_dot_m: tasa de giro máxima [rad/s] */

    /* Algoritmo (Tabla 2 del paper) */
    float eps_h;         /* epsilon fijo de la etapa 1 [m/s] */
    float eps_cost;      /* convergencia: |J_i - J_(i-1)| < eps_cost */
    float alpha1;        /* peso de la distancia final al blanco */
    float alpha2;        /* peso del rumbo final */
    float alpha3;        /* peso de epsilon en la etapa 2 */
    int max_iter;        /* iteraciones SCP como máximo (<= PG_MAX_ITER) */
    float final_heading; /* rumbo final deseado psi_f [rad] */
} pg_params;

/* Estado del parafoil al empezar a planificar (lo da la navegación). */
typedef struct {
    pg_vec2 pos;     /* posición respecto del blanco [m] */
    float heading;   /* rumbo de la velocidad respecto del aire [rad] */
    float altitude;  /* altura sobre el blanco [m] */
    float airspeed;  /* velocidad horizontal respecto del aire a esta altura [m/s] */
    float sink_rate; /* velocidad de descenso a esta altura, positiva [m/s] */
    pg_vec2 wind;    /* viento [m/s]; se supone igual en todas las alturas más bajas */
} pg_state;

/* Trayectoria de referencia: resultado de la guía, entrada del controlador. */
typedef struct {
    float t0;                       /* instante del nodo 0 en el reloj de quien llama [s] */
    float dt;                       /* paso entre nodos [s] */
    pg_vec2 pos[PG_N];              /* x_k [m] */
    pg_vec2 vel[PG_N];              /* u_k, velocidad respecto del aire [m/s] */
    float airspeed[PG_N];           /* v_k [m/s] */
    float heading[PG_N];            /* psi_k [rad] */
    float turn_rate[PG_N - 1];      /* delta_k [rad/s], constante en [t_k, t_k+1) */
    pg_vec2 wind_disp[PG_N - 1];    /* w_k, desplazamiento por viento en cada tramo [m] */
    float eps;                      /* holgura epsilon de la solución [m/s] */
} pg_trajectory;

/* Rellena los parámetros con los valores del paper (Tabla 2). */
void pg_default_params(pg_params *p);

#endif /* PG_TYPES_H */
