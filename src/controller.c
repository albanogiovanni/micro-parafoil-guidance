/*
 * Controlador de seguimiento de la trayectoria (Ec. 29 y 30).
 */
#include <math.h>

#include "pg_controller.h"
#include "pg_trajectory.h"

#define PG_PI 3.14159265f

static float clampf(float x, float lo, float hi)
{
    return (x < lo) ? lo : ((x > hi) ? hi : x);
}

/* Lleva un ángulo al rango [-pi, pi). */
static float wrap_angle(float a)
{
    a = fmodf(a + PG_PI, 2.0f * PG_PI);
    if (a < 0.0f) {
        a += 2.0f * PG_PI;
    }
    return a - PG_PI;
}

void pg_controller_default_params(pg_controller_params *p)
{
    p->k_heading = 0.5f;     /* 0.1 rad de error -> 0.05 rad/s extra */
    p->k_cross = 0.002f;     /* 20 m de error -> 0.04 rad/s extra */
    p->k_along = 0.01f;      /* 50 m adelantado -> freno simétrico 0.5 */
    p->sym_brake_max = 0.5f;
    p->turn_rate_max = 0.14f; /* Tabla 2 */
}

void pg_controller_update(const pg_controller_params *p, const pg_trajectory *tr,
                          float t, pg_vec2 pos, float heading, pg_controller_output *out)
{
    pg_reference ref;
    pg_trajectory_sample(tr, t, &ref);

    /* Errores en ejes de la trayectoria: tangente = dirección de la velocidad
     * respecto del suelo de la referencia; la normal derecha de (n, e) es
     * (-e, n), es decir, la tangente girada 90 grados en sentido horario. */
    pg_vec2 tangent = {cosf(ref.heading), sinf(ref.heading)};
    float speed = hypotf(ref.vel_ground.n, ref.vel_ground.e);
    if (speed > 0.1f) {
        tangent.n = ref.vel_ground.n / speed;
        tangent.e = ref.vel_ground.e / speed;
    }
    pg_vec2 err = {pos.n - ref.pos.n, pos.e - ref.pos.e};
    out->cross_track = -tangent.e * err.n + tangent.n * err.e;
    out->along_track = tangent.n * err.n + tangent.e * err.e;

    /* C1, Ec. 29: anticipación delta* más corrección. Si el parafoil quedó a
     * la derecha de la referencia, gira a la izquierda (y viceversa). */
    float cmd = ref.turn_rate + p->k_heading * wrap_angle(ref.heading - heading) -
                p->k_cross * out->cross_track;
    out->turn_rate_cmd = clampf(cmd, -p->turn_rate_max, p->turn_rate_max);
    out->brake_asym = out->turn_rate_cmd / p->turn_rate_max;

    /* C2, Ec. 30: si va adelantado, más freno simétrico para ir más lento. */
    out->brake_sym = clampf(p->k_along * out->along_track, 0.0f, p->sym_brake_max);
}
