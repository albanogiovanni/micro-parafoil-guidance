/*
 * Reference trajectory: reconstruction from the velocities and sampling at any
 * time.
 */
#ifndef PG_TRAJECTORY_H
#define PG_TRAJECTORY_H

#include "pg_types.h"

/* Reference at a given time. */
typedef struct {
    pg_vec2 pos;        /* x*(t) [m] */
    pg_vec2 vel_air;    /* u*(t), air-relative velocity [m/s] */
    pg_vec2 vel_ground; /* ground velocity (u* + wind) [m/s] */
    float heading;      /* psi*(t), air-relative heading [rad] */
    float turn_rate;    /* delta*(t) [rad/s] */
} pg_reference;

/* Fills pos[1..N-1], heading and turn_rate from pos[0], vel, airspeed,
 * wind_disp and dt (Eq. 18 and 11). */
void pg_trajectory_complete(pg_trajectory *tr);

/* Reference at time t (same clock as t0). Clamped to the first node before the
 * start and to the last node after the end. */
void pg_trajectory_sample(const pg_trajectory *tr, float t, pg_reference *ref);

/* Time of the last node, i.e. the predicted landing [s]. */
float pg_trajectory_end_time(const pg_trajectory *tr);

#endif /* PG_TRAJECTORY_H */
