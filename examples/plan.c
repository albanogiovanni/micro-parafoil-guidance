/*
 * Plans one landing and prints the trajectory.
 *
 * Small, slow parafoil released 500 m above the target, 40 m North and 60 m
 * East of it, with 4 m/s of wind blowing towards the East.
 */
#include <math.h>
#include <stdio.h>

#include "pg_guidance.h"
#include "pg_trajectory.h"

#define RAD2DEG 57.2957795f
#define MAX_EPS 1.0f /* [m/s] a plan with more velocity slack is not flyable */

static pg_guidance g;
static pg_trajectory plan;

int main(void)
{
    const pg_vec2 wind = {0.0f, 4.0f};

    pg_params p;
    pg_default_params(&p);
    p.turn_rate_max = 0.3f;
    p.alpha3 = 10.0f;                           /* needed below ~10 m/s of airspeed */
    p.final_heading = atan2f(-wind.e, -wind.n); /* land into the wind */
    if (pg_guidance_init(&g, &p) != PG_OK) {
        fprintf(stderr, "init failed\n");
        return 1;
    }

    const pg_state s = {
        .pos = {40.0f, 60.0f},
        .heading = 0.0f,
        .altitude = 500.0f,
        .airspeed = 8.0f,
        .sink_rate = 5.0f,
        .wind = wind,
    };
    pg_status st = pg_guidance_start(&g, &s, NULL, NULL);
    while (st == PG_RUNNING) {
        st = pg_guidance_iterate(&g);
    }
    if (g.iter == 0) {
        fprintf(stderr, "no solution\n");
        return 1;
    }
    pg_guidance_result(&g, &plan);

    printf("   t [s]   n [m]   e [m]  heading [deg]\n");
    for (int k = 0; k < PG_N; k++) {
        printf("%8.1f%8.1f%8.1f%15.0f\n", (double)((float)k * plan.dt), (double)plan.pos[k].n,
               (double)plan.pos[k].e, (double)(plan.heading[k] * RAD2DEG));
    }
    printf("\nconverged: %s (%d iterations)\n", st == PG_CONVERGED ? "yes" : "no", g.iter);
    printf("flight time: %.1f s\n", (double)pg_trajectory_end_time(&plan));
    printf("distance to target: %.2f m\n",
           (double)hypotf(plan.pos[PG_N - 1].n, plan.pos[PG_N - 1].e));
    printf("eps: %.3f m/s (%s)\n", (double)plan.eps,
           plan.eps < MAX_EPS ? "flyable" : "not flyable");

    pg_guidance_free(&g);
    return 0;
}
