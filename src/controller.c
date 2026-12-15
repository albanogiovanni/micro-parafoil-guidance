/*
 * Trajectory tracking controller (Eq. 29 and 30).
 */
#include <math.h>

#include "pg_controller.h"
#include "pg_trajectory.h"

#define PG_PI 3.14159265f

static float clampf(float x, float lo, float hi)
{
    return (x < lo) ? lo : ((x > hi) ? hi : x);
}

/* Wraps an angle to [-pi, pi). */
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
    p->k_heading = 0.5f;     /* 0.1 rad of error -> 0.05 rad/s */
    p->k_cross = 0.002f;     /* 20 m of error -> 0.04 rad/s */
    p->k_along = 0.01f;      /* 50 m ahead -> symmetric brake 0.5 */
    p->sym_brake_max = 0.5f;
    p->turn_rate_max = 0.14f; /* Table 2 */
}

void pg_controller_update(const pg_controller_params *p, const pg_trajectory *tr,
                          float t, pg_vec2 pos, float heading, pg_controller_output *out)
{
    pg_reference ref;
    pg_trajectory_sample(tr, t, &ref);

    /* Errors along the trajectory axes. The tangent is the direction of the
     * reference ground velocity; the right normal of (n, e) is (-e, n). */
    pg_vec2 tangent = {cosf(ref.heading), sinf(ref.heading)};
    float speed = hypotf(ref.vel_ground.n, ref.vel_ground.e);
    if (speed > 0.1f) {
        tangent.n = ref.vel_ground.n / speed;
        tangent.e = ref.vel_ground.e / speed;
    }
    pg_vec2 err = {pos.n - ref.pos.n, pos.e - ref.pos.e};
    out->cross_track = -tangent.e * err.n + tangent.n * err.e;
    out->along_track = tangent.n * err.n + tangent.e * err.e;

    /* C1, Eq. 29: feedforward delta* plus feedback. Right of the reference
     * means turn left, and vice versa. */
    float cmd = ref.turn_rate + p->k_heading * wrap_angle(ref.heading - heading) -
                p->k_cross * out->cross_track;
    out->turn_rate_cmd = clampf(cmd, -p->turn_rate_max, p->turn_rate_max);
    out->brake_asym = out->turn_rate_cmd / p->turn_rate_max;

    /* C2, Eq. 30: brake when ahead of the reference. */
    out->brake_sym = clampf(p->k_along * out->along_track, 0.0f, p->sym_brake_max);
}
