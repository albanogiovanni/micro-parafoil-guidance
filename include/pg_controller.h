/*
 * Controlador de seguimiento (Sec. 3.3.2 del paper, Ec. 29 y 30).
 *
 * El paper solo da la estructura y aclara que su controlador es "ilustrativo":
 *   freno asimétrico = delta*(t) + C1(error lateral)      Ec. 29
 *   freno simétrico  = C2(error longitudinal)             Ec. 30
 * Acá C1 y C2 son proporcionales. Las ganancias por defecto son un punto de
 * partida: hay que ajustarlas con el vehículo real.
 */
#ifndef PG_CONTROLLER_H
#define PG_CONTROLLER_H

#include "pg_types.h"

typedef struct {
    float k_heading;     /* [1/s] tasa de giro extra por cada rad de error de rumbo */
    float k_cross;       /* [rad/(s m)] tasa de giro extra por cada m de error lateral */
    float k_along;       /* [1/m] freno simétrico por cada m de adelanto */
    float sym_brake_max; /* freno simétrico máximo [0..1] */
    float turn_rate_max; /* psi_dot_m [rad/s]: saturación de la tasa de giro */
} pg_controller_params;

typedef struct {
    float turn_rate_cmd; /* tasa de giro pedida [rad/s], saturada a +-turn_rate_max */
    float brake_asym;    /* freno asimétrico [-1..1], positivo = giro a la derecha */
    float brake_sym;     /* freno simétrico [0..1] */
    float cross_track;   /* error lateral [m], positivo = a la derecha de la referencia */
    float along_track;   /* error longitudinal [m], positivo = adelantado */
} pg_controller_output;

void pg_controller_default_params(pg_controller_params *p);

/* Calcula los comandos en el instante t (mismo reloj que tr->t0) con la
 * posición pos [m] y el rumbo respecto del aire heading [rad] medidos. */
void pg_controller_update(const pg_controller_params *p, const pg_trajectory *tr,
                          float t, pg_vec2 pos, float heading, pg_controller_output *out);

#endif /* PG_CONTROLLER_H */
