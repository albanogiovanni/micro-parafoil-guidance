/*
 * Software de vuelo bajo prueba: el lazo del CanSat de docs/guia.md (9.6),
 * reescrito como máquina de estados para que lo maneje el simulador:
 *   1. giro a tasa máxima para estimar el viento;
 *   2. primer plan contra el viento;
 *   3. seguimiento a 20 Hz y re-planificación con cada fix del GPS.
 * Además, mide cuánto tarda cada parte.
 */
#ifndef FLIGHT_H
#define FLIGHT_H

#include <stdbool.h>
#include <stdint.h>

#include "pg_controller.h"
#include "pg_guidance.h"
#include "pg_replan.h"
#include "pg_trajectory.h"
#include "pg_wind.h"
#include "sim.h"

#define CTRL_PERIOD 0.05f /* controlador a 20 Hz [s] */
#define MAX_EPS 1.0f      /* [m/s] un plan con más holgura no es volable */

typedef struct {
    uint32_t n;
    float sum, min, max;
} stat;

void stat_reset(stat *s);
void stat_add(stat *s, float x);
float stat_mean(const stat *s);

typedef enum { PHASE_WIND, PHASE_TRACK, PHASE_NO_PLAN } flight_phase;

typedef struct {
    /* Configuración */
    pg_controller_params cp;
    pg_replan_params rp;
    int wind_fixes;       /* fixes del giro inicial */
    float wind_abort_alt; /* debajo de esta altura se deja de girar [m] */

    /* Estado */
    flight_phase phase;
    pg_wind_estimator we;
    pg_vec2 wind;
    int fixes;
    pg_state s;
    gps_fix fix;
    float t_fix;
    float sink_filt;
    pg_trajectory plan;
    pg_controller_output ctrl;

    /* Tiempos [us] */
    stat scp_us;       /* cada iteración SCP (un SOCP) del primer plan */
    stat replan_us;    /* cada pg_replan completo */
    stat replan_iters; /* iteraciones SCP por re-plan */
    stat qoco_iters;   /* iteraciones de QOCO por SOCP */
    stat ctrl_us;      /* pg_controller_update */
    stat wind_us;      /* pg_wind_update */
    stat need_us;      /* pg_replan_needed */
    float plan_us;     /* primer plan completo */
    int plan_iters;
    pg_status plan_status;

    /* Reacción */
    float t_first_plan;  /* instante en que el primer plan queda listo [s] */
    float block_total;   /* tiempo total con los frenos congelados por cálculo [s] */
    float block_max;     /* bloqueo más largo [s] */
    int ctrl_missed;     /* ciclos del controlador perdidos por cálculo */
    int replans, replans_ok, replans_eps, replans_err;

    /* Precisión del seguimiento */
    stat cross_abs; /* |error lateral| [m] */
    float wind_err; /* |viento estimado - real| al hacer el primer plan [m/s] */
} flight;

/* g ya tiene que estar inicializado (pg_guidance_init); p son los
 * parámetros de la guía para este vuelo (se copian en g->params). */
void flight_init(flight *f, pg_guidance *g, const pg_params *p, const scenario *sc);

/* Llega un fix del GPS en el instante t. Devuelve cuántos segundos estuvo
 * calculando (en ese tiempo el vehículo vuela con los frenos congelados). */
float flight_on_gps(flight *f, pg_guidance *g, const scenario *sc, const sim_state *truth,
                    float t, const gps_fix *fix);

/* Controlador: frenos para el instante t. */
void flight_control(flight *f, float t, float *brake_asym, float *brake_sym);

#endif /* FLIGHT_H */
