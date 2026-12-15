/*
 * Vertical model (paper Sec. 2.3): air density, speeds and flight time as a
 * function of altitude.
 */
#ifndef PG_ATMOSPHERE_H
#define PG_ATMOSPHERE_H

#include "pg_types.h"

/* Air density at altitude z, Eq. 2 [kg/m^3]. */
float pg_air_density(const pg_params *p, float z);

/* Speed at altitude z given speed0 at altitude z0, Eq. 6. Valid for both the
 * horizontal speed v and the sink rate r. */
float pg_speed_at_altitude(const pg_params *p, float speed0, float z0, float z);

/* Time to descend from z0 to z (z <= z0) with sink rate sink0 at z0, Eq. 7.
 * With z = 0 it is the flight time t_f of Eq. 9 [s]. */
float pg_time_to_altitude(const pg_params *p, float sink0, float z0, float z);

/* Altitude at time t, with t = 0 at z0, Eq. 8 [m]. */
float pg_altitude_at_time(const pg_params *p, float sink0, float z0, float t);

#endif /* PG_ATMOSPHERE_H */
