/*
 * Tracking controller (paper Sec. 3.3.2, Eq. 29 and 30).
 *
 *   asymmetric brake = delta*(t) + C1(cross-track error)   Eq. 29
 *   symmetric brake  = C2(along-track error)               Eq. 30
 *
 * The paper only gives this structure. Here C1 and C2 are proportional, and
 * the default gains are a starting point: tune them on the real vehicle.
 */
#ifndef PG_CONTROLLER_H
#define PG_CONTROLLER_H

#include "pg_types.h"

typedef struct {
    float k_heading;     /* [1/s] turn rate per rad of heading error */
    float k_cross;       /* [rad/(s m)] turn rate per m of cross-track error */
    float k_along;       /* [1/m] symmetric brake per m ahead of the reference */
    float sym_brake_max; /* maximum symmetric brake [0..1] */
    float turn_rate_max; /* psi_dot_m [rad/s]: turn rate at full asymmetric brake */
} pg_controller_params;

typedef struct {
    float turn_rate_cmd; /* commanded turn rate [rad/s], limited to +-turn_rate_max */
    float brake_asym;    /* asymmetric brake [-1..1], positive = right turn */
    float brake_sym;     /* symmetric brake [0..1] */
    float cross_track;   /* [m], positive = right of the reference */
    float along_track;   /* [m], positive = ahead of the reference */
} pg_controller_output;

void pg_controller_default_params(pg_controller_params *p);

/* Computes the commands at time t (same clock as tr->t0) from the measured
 * position pos [m] and air-relative heading [rad]. */
void pg_controller_update(const pg_controller_params *p, const pg_trajectory *tr,
                          float t, pg_vec2 pos, float heading, pg_controller_output *out);

#endif /* PG_CONTROLLER_H */
