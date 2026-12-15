/*
 * Common types.
 *
 * Conventions used across the library:
 *   - Horizontal plane with the origin at the landing point:
 *     n = North (x1 in the paper), e = East (x2 in the paper).
 *   - Altitude z above the landing point.
 *   - Heading psi from North, clockwise: velocity = v * (cos psi, sin psi).
 *   - Heading and airspeed are relative to the air, not to the ground.
 *   - Turn rate delta = d(psi)/dt, positive = right turn.
 *   - Sink rate positive down.
 *   - Wind points where the air is going, not where it comes from.
 *   - SI units: m, s, rad, kg/m^3.
 */
#ifndef PG_TYPES_H
#define PG_TYPES_H

#include <stdbool.h>

#include "pg_config.h"

/* Horizontal vector: position [m], velocity [m/s] or displacement [m]. */
typedef struct {
    float n; /* North */
    float e; /* East */
} pg_vec2;

typedef enum {
    PG_OK = 0,
    PG_RUNNING,          /* not converged yet: call pg_guidance_iterate again */
    PG_CONVERGED,        /* both stages converged; check eps to know if the plan is flyable */
    PG_MAX_ITER_REACHED, /* iteration limit reached; the last solution is usable */
    PG_ERROR_INPUT,      /* invalid parameters or state */
    PG_ERROR_SETUP,      /* QOCO could not be initialized */
    PG_ERROR_SOLVER      /* QOCO failed in this iteration; the previous solution is kept */
} pg_status;

/* Model and algorithm parameters. Defaults: pg_default_params(). */
typedef struct {
    /* Air density, Eq. 2: rho(z) = ch * (1 - z*cz)^ce */
    float rho_ch; /* [kg/m^3] */
    float rho_cz; /* [1/m] */
    float rho_ce; /* [-] */

    /* Vehicle */
    float turn_rate_max; /* psi_dot_m: maximum turn rate [rad/s] */

    /* Algorithm (Table 2 of the paper) */
    float eps_h;         /* fixed epsilon of stage 1 [m/s] */
    float eps_cost;      /* convergence: |J_i - J_(i-1)| < eps_cost */
    float alpha1;        /* weight of the final distance to the target */
    float alpha2;        /* weight of the final heading */
    float alpha3;        /* weight of epsilon in stage 2; keep it > alpha2 / final airspeed,
                          * or the plan may need impossible speeds (large eps) */
    int max_iter;        /* maximum SCP iterations (<= PG_MAX_ITER) */
    float final_heading; /* desired final heading psi_f [rad] */
} pg_params;

/* Parafoil state at the start of a plan (from navigation). */
typedef struct {
    pg_vec2 pos;     /* position relative to the target [m] */
    float heading;   /* heading of the air-relative velocity [rad] */
    float altitude;  /* altitude above the target [m] */
    float airspeed;  /* horizontal airspeed at this altitude [m/s] */
    float sink_rate; /* sink rate at this altitude, positive [m/s] */
    pg_vec2 wind;    /* wind [m/s]; assumed equal at all lower altitudes */
} pg_state;

/* Reference trajectory: output of the guidance, input of the controller. */
typedef struct {
    float t0;                       /* time of node 0 on the caller's clock [s] */
    float dt;                       /* time between nodes [s] */
    pg_vec2 pos[PG_N];              /* x_k [m] */
    pg_vec2 vel[PG_N];              /* u_k, air-relative velocity [m/s] */
    float airspeed[PG_N];           /* v_k [m/s] */
    float heading[PG_N];            /* psi_k [rad] */
    float turn_rate[PG_N - 1];      /* delta_k [rad/s], constant over [t_k, t_k+1) */
    pg_vec2 wind_disp[PG_N - 1];    /* w_k, wind displacement over each segment [m] */
    float eps;                      /* velocity slack epsilon [m/s]; ~0 if the plan is flyable */
} pg_trajectory;

/* Fills the parameters with the values of the paper (Table 2). */
void pg_default_params(pg_params *p);

#endif /* PG_TYPES_H */
