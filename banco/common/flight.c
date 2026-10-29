#include <math.h>
#include <stddef.h>

#include "flight.h"
#include "platform.h"

void stat_reset(stat *s)
{
    s->n = 0;
    s->sum = 0.0f;
    s->min = INFINITY;
    s->max = -INFINITY;
}

void stat_add(stat *s, float x)
{
    s->n++;
    s->sum += x;
    s->min = fminf(s->min, x);
    s->max = fmaxf(s->max, x);
}

float stat_mean(const stat *s)
{
    return s->n ? s->sum / (float)s->n : 0.0f;
}

static float elapsed_us(uint64_t c0)
{
    return plat_cycles_to_us(plat_cycles() - c0);
}

void flight_init(flight *f, pg_guidance *g, const pg_params *p, const scenario *sc)
{
    g->params = *p;

    pg_controller_default_params(&f->cp);
    f->cp.turn_rate_max = sc->turn_rate_max;

    /* Valores de la guía para el CanSat (9.3). */
    pg_replan_default_params(&f->rp);
    f->rp.period = 10.0f;
    f->rp.max_deviation = 15.0f;
    f->rp.min_time_to_go = 10.0f;
    f->rp.max_iter = 10;

    /* Un giro de 360 grados a la tasa máxima, en fixes del GPS. */
    f->wind_fixes = (int)ceilf(6.2831853f / p->turn_rate_max * sc->gps_hz) + 1;
    f->wind_abort_alt = 0.5f * sc->alt0;

    f->phase = PHASE_WIND;
    pg_wind_init(&f->we, 0.95f, 1.5f);
    f->wind.n = 0.0f;
    f->wind.e = 0.0f;
    f->fixes = 0;
    f->t_fix = 0.0f;
    f->sink_filt = sc->sink0;
    f->ctrl.brake_asym = 1.0f;
    f->ctrl.brake_sym = 0.0f;

    stat_reset(&f->scp_us);
    stat_reset(&f->replan_us);
    stat_reset(&f->replan_iters);
    stat_reset(&f->qoco_iters);
    stat_reset(&f->ctrl_us);
    stat_reset(&f->wind_us);
    stat_reset(&f->need_us);
    stat_reset(&f->cross_abs);
    f->plan_us = 0.0f;
    f->plan_iters = 0;
    f->plan_status = PG_ERROR_INPUT;
    f->t_first_plan = NAN;
    f->block_total = 0.0f;
    f->block_max = 0.0f;
    f->ctrl_missed = 0;
    f->replans = f->replans_ok = f->replans_eps = f->replans_err = 0;
    f->wind_err = NAN;
}

/* pg_state a partir del fix (como cansat_state de la guía, con el blanco en el origen). */
static void make_state(flight *f, const gps_fix *fix)
{
    /* La altura del GPS es ruidosa: el descenso se filtra (pasa bajos). */
    f->sink_filt += 0.3f * (fix->vel_down - f->sink_filt);

    pg_state *s = &f->s;
    s->pos = fix->pos;
    s->altitude = fix->alt;
    s->sink_rate = fmaxf(f->sink_filt, 0.5f);
    s->wind = f->wind;
    pg_vec2 u = {fix->vel.n - f->wind.n, fix->vel.e - f->wind.e};
    s->heading = atan2f(u.e, u.n);
    s->airspeed = f->we.valid ? f->we.airspeed : hypotf(u.n, u.e);
}

static void set_final_heading(pg_guidance *g, pg_vec2 wind)
{
    if (hypotf(wind.n, wind.e) > 1.0f) {
        g->params.final_heading = atan2f(-wind.e, -wind.n); /* contra el viento */
    } /* con viento casi nulo la dirección es ruido: queda la del escenario */
}

/* Primer plan, en frío, midiendo cada iteración SCP. */
static void first_plan(flight *f, pg_guidance *g, float t)
{
    set_final_heading(g, f->wind);
    uint64_t c0 = plat_cycles();
    pg_status st = pg_guidance_start(g, &f->s, NULL, NULL);
    int qoco_prev = 0;
    while (st == PG_RUNNING) {
        uint64_t c1 = plat_cycles();
        st = pg_guidance_iterate(g);
        stat_add(&f->scp_us, elapsed_us(c1));
        stat_add(&f->qoco_iters, (float)(g->solver_iters - qoco_prev));
        qoco_prev = g->solver_iters;
    }
    if (g->iter > 0) {
        pg_guidance_result(g, &f->plan);
        f->plan.t0 = t;
    }
    f->plan_us = elapsed_us(c0);
    f->plan_iters = g->iter;
    f->plan_status = st;
    f->phase = (g->iter > 0) ? PHASE_TRACK : PHASE_NO_PLAN;
}

static void replan(flight *f, pg_guidance *g, float t)
{
    set_final_heading(g, f->wind);
    pg_trajectory next;
    uint64_t c0 = plat_cycles();
    pg_status st = pg_replan(g, &f->rp, &f->s, &f->plan, t, &next);
    stat_add(&f->replan_us, elapsed_us(c0));
    stat_add(&f->replan_iters, (float)g->iter);
    f->replans++;
    if (st != PG_CONVERGED && st != PG_MAX_ITER_REACHED) {
        f->replans_err++; /* se sigue el plan anterior */
    } else if (next.eps >= MAX_EPS) {
        f->replans_eps++;
    } else {
        f->plan = next;
        f->replans_ok++;
    }
}

float flight_on_gps(flight *f, pg_guidance *g, const scenario *sc, const sim_state *truth,
                    float t, const gps_fix *fix)
{
    uint64_t c0 = plat_cycles();
    f->fix = *fix;
    f->t_fix = t;
    f->fixes++;

    uint64_t c1 = plat_cycles();
    pg_wind_update(&f->we, fix->vel);
    stat_add(&f->wind_us, elapsed_us(c1));
    if (f->we.valid) {
        f->wind = f->we.wind;
    }
    make_state(f, fix);

    if (f->phase == PHASE_WIND) {
        if ((f->fixes >= f->wind_fixes && f->we.valid) || fix->alt < f->wind_abort_alt) {
            pg_vec2 w = sim_mean_wind(sc, truth->alt);
            f->wind_err = hypotf(f->wind.n - w.n, f->wind.e - w.e);
            first_plan(f, g, t);
        }
    } else if (f->phase == PHASE_TRACK) {
        uint64_t c2 = plat_cycles();
        bool need = pg_replan_needed(&f->rp, &f->plan, t, f->s.pos);
        stat_add(&f->need_us, elapsed_us(c2));
        if (need) {
            replan(f, g, t);
        }
    }

    float busy = elapsed_us(c0) * 1e-6f;
    if (f->phase == PHASE_TRACK && isnan(f->t_first_plan)) {
        f->t_first_plan = t + busy;
    }
    f->block_total += busy;
    f->block_max = fmaxf(f->block_max, busy);
    f->ctrl_missed += (int)(busy / CTRL_PERIOD);
    return busy;
}

void flight_control(flight *f, float t, float *brake_asym, float *brake_sym)
{
    if (f->phase == PHASE_TRACK) {
        /* Entre fixes, la posición se extrapola con la última velocidad del GPS. */
        float dt = t - f->t_fix;
        pg_vec2 pos = {f->s.pos.n + f->fix.vel.n * dt, f->s.pos.e + f->fix.vel.e * dt};
        uint64_t c0 = plat_cycles();
        pg_controller_update(&f->cp, &f->plan, t, pos, f->s.heading, &f->ctrl);
        stat_add(&f->ctrl_us, elapsed_us(c0));
        stat_add(&f->cross_abs, fabsf(f->ctrl.cross_track));
    } else if (f->phase == PHASE_NO_PLAN) {
        f->ctrl.brake_asym = 0.3f; /* respaldo: espiral suave */
        f->ctrl.brake_sym = 0.0f;
    } else {
        f->ctrl.brake_asym = 1.0f; /* giro para estimar el viento */
        f->ctrl.brake_sym = 0.0f;
    }
    *brake_asym = f->ctrl.brake_asym;
    *brake_sym = f->ctrl.brake_sym;
}
