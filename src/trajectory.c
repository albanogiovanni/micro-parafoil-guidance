/*
 * Reference trajectory.
 *
 * Between nodes the velocity u is linear (Eq. 14) and the wind adds w_k / dt
 * metres per second, so the position is quadratic in t and matches
 * x_(k+1) = x_k + dt/2 (u_k + u_(k+1)) + w_k at the nodes (Eq. 18).
 */
#include <math.h>

#include "pg_trajectory.h"

void pg_trajectory_complete(pg_trajectory *tr)
{
    const float dt = tr->dt;
    for (int k = 0; k < PG_N - 1; k++) {
        const pg_vec2 u0 = tr->vel[k];
        const pg_vec2 u1 = tr->vel[k + 1];
        /* Eq. 18 */
        tr->pos[k + 1].n = tr->pos[k].n + 0.5f * dt * (u0.n + u1.n) + tr->wind_disp[k].n;
        tr->pos[k + 1].e = tr->pos[k].e + 0.5f * dt * (u0.e + u1.e) + tr->wind_disp[k].e;
        /* Eq. 11 with du/dt ~ (u_(k+1) - u_k)/dt and ||u||^2 ~ v_k^2. */
        float dn = u1.n - u0.n;
        float de = u1.e - u0.e;
        float v2 = tr->airspeed[k] * tr->airspeed[k];
        tr->turn_rate[k] = (u0.n * de - u0.e * dn) / (dt * v2);
    }
    for (int k = 0; k < PG_N; k++) {
        tr->heading[k] = atan2f(tr->vel[k].e, tr->vel[k].n);
    }
}

void pg_trajectory_sample(const pg_trajectory *tr, float t, pg_reference *ref)
{
    const float dt = tr->dt;
    float tau = t - tr->t0;
    int k;
    float s; /* time since node k [s] */

    if (tau <= 0.0f) {
        k = 0;
        s = 0.0f;
    } else if (tau >= dt * (float)(PG_N - 1)) {
        k = PG_N - 2; /* past the end: stay at the last node */
        s = dt;
    } else {
        k = (int)(tau / dt);
        if (k > PG_N - 2) {
            k = PG_N - 2;
        }
        s = tau - (float)k * dt;
    }

    const float lambda = s / dt;
    const pg_vec2 u0 = tr->vel[k];
    const pg_vec2 du = {tr->vel[k + 1].n - u0.n, tr->vel[k + 1].e - u0.e};
    const pg_vec2 w = tr->wind_disp[k];

    ref->vel_air.n = u0.n + lambda * du.n; /* Eq. 14 */
    ref->vel_air.e = u0.e + lambda * du.e;
    ref->pos.n = tr->pos[k].n + s * u0.n + 0.5f * s * lambda * du.n + lambda * w.n;
    ref->pos.e = tr->pos[k].e + s * u0.e + 0.5f * s * lambda * du.e + lambda * w.e;
    ref->vel_ground.n = ref->vel_air.n + w.n / dt;
    ref->vel_ground.e = ref->vel_air.e + w.e / dt;
    ref->heading = atan2f(ref->vel_air.e, ref->vel_air.n);
    ref->turn_rate = tr->turn_rate[k];
}

float pg_trajectory_end_time(const pg_trajectory *tr)
{
    return tr->t0 + tr->dt * (float)(PG_N - 1);
}
