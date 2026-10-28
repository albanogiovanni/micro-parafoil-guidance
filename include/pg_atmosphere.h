/*
 * Modelo vertical del paper (Sec. 2.3): densidad del aire, velocidades y
 * tiempo de vuelo en función de la altura.
 */
#ifndef PG_ATMOSPHERE_H
#define PG_ATMOSPHERE_H

#include "pg_types.h"

/* Densidad del aire a la altura z, Ec. 2 [kg/m^3]. */
float pg_air_density(const pg_params *p, float z);

/* Velocidad a la altura z sabiendo que a la altura z0 vale speed0, Ec. 6.
 * Sirve para la velocidad horizontal v y para la de descenso r. */
float pg_speed_at_altitude(const pg_params *p, float speed0, float z0, float z);

/* Tiempo que tarda en bajar de z0 a z (z <= z0) si en z0 desciende a
 * sink0 m/s, Ec. 7. Con z = 0 da el tiempo de vuelo t_f de la Ec. 9 [s]. */
float pg_time_to_altitude(const pg_params *p, float sink0, float z0, float z);

/* Altura en el instante t, contando t = 0 en z0, Ec. 8 [m]. */
float pg_altitude_at_time(const pg_params *p, float sink0, float z0, float t);

#endif /* PG_ATMOSPHERE_H */
