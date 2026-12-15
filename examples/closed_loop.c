/*
 * Full flight loop against a minimal simulator: estimate the wind, plan, track
 * and replan until landing.
 *
 * The simulator is kinematic: constant airspeed, sink rate and wind, turn rate
 * proportional to the asymmetric brake, no effect of the symmetric brake and no
 * sensor noise. It shows how the pieces fit together; it does not predict real
 * landing accuracy.
 */
#include <math.h>
#include <stdbool.h>
#include <stdio.h>

#include "pg_controller.h"
#include "pg_guidance.h"
#include "pg_replan.h"
#include "pg_trajectory.h"
#include "pg_wind.h"

#define TURN_RATE_MAX 0.3f /* [rad/s] */
#define STEP 0.05f         /* [s] controller period */
#define STEPS_PER_FIX 20   /* one GPS fix per second */
#define WIND_FIXES 22      /* fixes of the initial turn: 360 deg at 0.3 rad/s */
#define MAX_EPS 1.0f       /* [m/s] a plan with more velocity slack is not flyable */

/* ---- Simulated vehicle ---- */

typedef struct {
    float t;
    pg_vec2 pos;
    float altitude;
    float heading;
    float airspeed;
    float sink_rate;
    pg_vec2 wind;
} simulator;

static pg_vec2 ground_velocity(const simulator *sim)
{
    pg_vec2 v = {sim->airspeed * cosf(sim->heading) + sim->wind.n,
                 sim->airspeed * sinf(sim->heading) + sim->wind.e};
    return v;
}

static void simulate_step(simulator *sim, float brake_asym)
{
    pg_vec2 v = ground_velocity(sim);
    sim->pos.n += v.n * STEP;
    sim->pos.e += v.e * STEP;
    sim->altitude -= sim->sink_rate * STEP;
    sim->heading += brake_asym * TURN_RATE_MAX * STEP;
    sim->t += STEP;
}

/* ---- Flight software ---- */

static pg_guidance g;
static pg_trajectory plan;

/* Builds the state from navigation data and the wind estimate. */
static pg_state make_state(const simulator *sim, const pg_wind_estimator *we)
{
    pg_vec2 ground = ground_velocity(sim); /* GPS velocity on a real vehicle */
    pg_vec2 air = {ground.n - we->wind.n, ground.e - we->wind.e};
    pg_state s;
    s.pos = sim->pos;
    s.heading = atan2f(air.e, air.n);
    s.altitude = sim->altitude;
    s.airspeed = we->airspeed;
    s.sink_rate = sim->sink_rate;
    s.wind = we->wind;
    return s;
}

int main(void)
{
    simulator sim = {
        .pos = {40.0f, 60.0f},
        .altitude = 500.0f,
        .airspeed = 8.0f,
        .sink_rate = 5.0f,
        .wind = {0.0f, 4.0f},
    };

    pg_params p;
    pg_default_params(&p);
    p.turn_rate_max = 0.75f * TURN_RATE_MAX; /* leave margin for the controller */
    p.alpha3 = 10.0f;                        /* needed below ~10 m/s of airspeed */
    pg_controller_params cp;
    pg_controller_default_params(&cp);
    cp.turn_rate_max = TURN_RATE_MAX;
    pg_replan_params rp;
    pg_replan_default_params(&rp);
    rp.max_deviation = 15.0f;
    rp.min_time_to_go = 10.0f;
    pg_wind_estimator we;
    pg_wind_init(&we, 0.95f, 1.5f);
    if (pg_guidance_init(&g, &p) != PG_OK) {
        fprintf(stderr, "init failed\n");
        return 1;
    }

    /* 1. Turn in a full circle to estimate the wind. */
    for (int i = 0; i < WIND_FIXES; i++) {
        pg_wind_update(&we, ground_velocity(&sim));
        for (int k = 0; k < STEPS_PER_FIX; k++) {
            simulate_step(&sim, 1.0f);
        }
    }
    if (!we.valid) {
        fprintf(stderr, "no wind estimate\n");
        return 1;
    }
    printf("t = %5.1f s  wind: n = %.2f, e = %.2f m/s  airspeed: %.2f m/s\n", (double)sim.t,
           (double)we.wind.n, (double)we.wind.e, (double)we.airspeed);

    /* 2. First plan, landing into the wind. */
    g.params.final_heading = atan2f(-we.wind.e, -we.wind.n);
    pg_state s = make_state(&sim, &we);
    pg_status st = pg_guidance_start(&g, &s, NULL, NULL);
    while (st == PG_RUNNING) {
        st = pg_guidance_iterate(&g);
    }
    if (g.iter == 0) {
        fprintf(stderr, "no solution\n");
        return 1;
    }
    pg_guidance_result(&g, &plan);
    plan.t0 = sim.t;
    printf("t = %5.1f s  first plan: %d iterations, eps = %.3f m/s\n", (double)sim.t, g.iter,
           (double)plan.eps);

    /* 3. Track the plan and replan until landing. */
    for (int step = 1; sim.altitude > 0.0f; step++) {
        s = make_state(&sim, &we);
        if (step % STEPS_PER_FIX == 0) {
            pg_wind_update(&we, ground_velocity(&sim));
            if (pg_replan_needed(&rp, &plan, sim.t, s.pos)) {
                pg_trajectory next;
                st = pg_replan(&g, &rp, &s, &plan, sim.t, &next);
                bool ok = (st == PG_CONVERGED || st == PG_MAX_ITER_REACHED) && next.eps < MAX_EPS;
                if (ok) {
                    plan = next; /* otherwise keep the previous plan */
                }
                printf("t = %5.1f s  replan: %d iterations, %s\n", (double)sim.t, g.iter,
                       ok ? "accepted" : "rejected");
            }
        }
        pg_controller_output out;
        pg_controller_update(&cp, &plan, sim.t, s.pos, s.heading, &out);
        simulate_step(&sim, out.brake_asym);
    }
    printf("t = %5.1f s  landed %.1f m from the target\n", (double)sim.t,
           (double)hypotf(sim.pos.n, sim.pos.e));

    pg_guidance_free(&g);
    return 0;
}
