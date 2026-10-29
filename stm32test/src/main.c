/*
 * Banco de pruebas de micro-parafoil-guidance en el STM32F411.
 *
 * Todo corre en la placa: el simulador del vuelo (sim.c), el software de
 * vuelo con la guía (flight.c) y las mediciones. La salida va por la UART.
 *
 *   1. Memoria: heap de QOCO, tamaño de los structs.
 *   2. Plan en frío del ejemplo del CanSat (docs/guia.md 9.2): tiempo y costo
 *      de cada iteración SCP, repetido para ver la dispersión del tiempo.
 *   3. Vuelos completos simulados: varios escenarios x RUNS corridas con
 *      ruido distinto. El tiempo de cálculo medido se le descuenta al vuelo:
 *      mientras la guía calcula, el vehículo sigue volando con los frenos
 *      congelados, igual que en vuelo real.
 *
 * Las líneas que empiezan con "PLAN,", "RUN,", "SUM," y "TRK," son CSV para
 * tools/capture.py; el resto es para leer.
 */
#include <math.h>
#include <stdbool.h>

#include "flight.h"
#include "out.h"
#include "pg_heap.h"
#include "platform.h"
#include "sim.h"

#ifndef RUNS
#define RUNS 3
#endif
#ifndef TRACE
#define TRACE 0
#endif

#define SIM_DT 0.01f   /* paso del simulador [s] */
#define COLD_REPEAT 5  /* repeticiones del plan en frío */
#define MISS_LIMIT 15.0f /* [m] una corrida que aterriza más lejos se marca */
#define RAD2DEG 57.2957795f

static pg_guidance g;
static flight f;

/* Escenarios: los cuatro de la guía (9.6) y uno con viento más difícil. */
static const scenario SCENARIOS[] = {
    {"40N_60E_w4E", {40.0f, 60.0f}, 500.0f, 0.0f, 8.0f, 5.0f, 0.3f, 0.5f,
     {0.0f, 4.0f}, 0.0f, 0.0f, 1.0f, 1.0f, 1.0f, 0.3f, 0.5f},
    {"200N_150W_w4.7", {200.0f, -150.0f}, 500.0f, 0.0f, 8.0f, 5.0f, 0.3f, 0.5f,
     {-3.3f, 3.3f}, 0.0f, 0.0f, 1.0f, 1.0f, 1.0f, 0.3f, 0.5f},
    {"300S_250W_w4", {-300.0f, -250.0f}, 500.0f, 0.0f, 8.0f, 5.0f, 0.3f, 0.5f,
     {2.83f, -2.83f}, 0.0f, 0.0f, 1.0f, 1.0f, 1.0f, 0.3f, 0.5f},
    {"sobre_blanco_sin_viento", {0.0f, 0.0f}, 500.0f, 0.0f, 8.0f, 5.0f, 0.3f, 0.5f,
     {0.0f, 0.0f}, 0.0f, 0.0f, 1.0f, 1.0f, 1.0f, 0.3f, 0.5f},
    {"cizalladura_rafagas", {40.0f, 60.0f}, 500.0f, 0.0f, 8.0f, 5.0f, 0.3f, 1.0f,
     {0.0f, 4.0f}, 0.4f, 0.8f, 5.0f, 1.0f, 1.0f, 0.3f, 0.5f},
};
#define N_SCENARIOS ((int)(sizeof(SCENARIOS) / sizeof(SCENARIOS[0])))

/* Parámetros de la guía para el CanSat (docs/guia.md 9.2 y 9.6). */
static pg_params cansat_params(float turn_rate_max)
{
    pg_params p;
    pg_default_params(&p);
    p.turn_rate_max = turn_rate_max;
    p.alpha3 = 10.0f; /* airspeed < 10 m/s: ver la nota de la sección 5 */
    return p;
}

static float wrap_deg(float a)
{
    a = fmodf(a + 180.0f, 360.0f);
    return (a < 0.0f ? a + 360.0f : a) - 180.0f;
}

static const char *status_name(pg_status st)
{
    switch (st) {
    case PG_OK: return "OK";
    case PG_RUNNING: return "RUNNING";
    case PG_CONVERGED: return "CONVERGED";
    case PG_MAX_ITER_REACHED: return "MAX_ITER";
    case PG_ERROR_INPUT: return "ERROR_INPUT";
    case PG_ERROR_SETUP: return "ERROR_SETUP";
    case PG_ERROR_SOLVER: return "ERROR_SOLVER";
    }
    return "?";
}

static void print_memory(void)
{
    out("\n--- 1. Memoria ---\n");
    out("sizeof(pg_guidance)   %u B (estatico)\n", (unsigned)sizeof(pg_guidance));
    out("sizeof(pg_trajectory) %u B\n", (unsigned)sizeof(pg_trajectory));
    out("heap QOCO en uso      %u B (pico %u B)\n", (unsigned)pg_heap_in_use(),
        (unsigned)pg_heap_peak());
    if (plat_heap_free()) {
        out("RAM libre heap-pila   %u B\n", (unsigned)plat_heap_free());
    }
}

/* --- 2. Plan en frío ------------------------------------------------------ */

static bool cold_plan(void)
{
    out("\n--- 2. Plan en frio (CanSat de la guia 9.2: 40 m N, 60 m E, 500 m, viento 4 m/s al E) ---\n");
    pg_params p = cansat_params(0.3f);
    p.final_heading = atan2f(-4.0f, -0.0f); /* contra el viento: Oeste */
    g.params = p;
    pg_state s = {{40.0f, 60.0f}, 0.0f, 500.0f, 8.0f, 5.0f, {0.0f, 4.0f}};

    stat total;
    stat_reset(&total);
    pg_trajectory plan;
    pg_status st = PG_ERROR_INPUT;
    for (int r = 0; r < COLD_REPEAT; r++) {
        bool print = (r == 0);
        if (print) {
            out("iter etapa        costo  qoco_it     t_us\n");
        }
        uint32_t c0 = plat_cycles();
        st = pg_guidance_start(&g, &s, NULL, NULL);
        int qoco_prev = 0;
        while (st == PG_RUNNING) {
            uint32_t c1 = plat_cycles();
            int stage = g.stage;
            st = pg_guidance_iterate(&g);
            float us = plat_cycles_to_us(plat_cycles() - c1);
            if (print && g.iter > 0 && st != PG_ERROR_SOLVER) {
                out("%4d %5d %12.4f %8d %8.0f\n", g.iter, stage, (double)g.cost[g.iter - 1],
                    g.solver_iters - qoco_prev, (double)us);
                out("PLAN,%d,%d,%.5f,%d,%.1f\n", g.iter, stage, (double)g.cost[g.iter - 1],
                    g.solver_iters - qoco_prev, (double)us);
            }
            qoco_prev = g.solver_iters;
        }
        stat_add(&total, plat_cycles_to_us(plat_cycles() - c0));
        if (g.iter == 0) {
            out("sin solucion: %s\n", status_name(st));
            return false;
        }
        pg_guidance_result(&g, &plan);
    }

    pg_vec2 land = plan.pos[PG_N - 1];
    out("estado %s, %d iteraciones SCP, %d de QOCO (etapa 2 desde la %d)\n", status_name(st),
        g.iter, g.solver_iters, g.stage1_iter + 1);
    out("plan completo: min %.1f ms, media %.1f ms, max %.1f ms (%d repeticiones)\n",
        (double)(total.min * 1e-3f), (double)(stat_mean(&total) * 1e-3f),
        (double)(total.max * 1e-3f), COLD_REPEAT);
    out("por iteracion SCP: %.1f ms\n", (double)(stat_mean(&total) * 1e-3f / (float)g.iter));
    out("tiempo de vuelo %.1f s (dt %.2f s), aterrizaje previsto n=%.2f e=%.2f m, "
        "rumbo final %.0f deg, eps %.3f m/s\n",
        (double)pg_trajectory_end_time(&plan), (double)plan.dt, (double)land.n, (double)land.e,
        (double)(plan.heading[PG_N - 1] * RAD2DEG), (double)plan.eps);
    return true;
}

/* --- 3. Vuelos -------------------------------------------------------------- */

typedef struct {
    float miss, heading_err, ground_speed, t_land;
} landing;

static landing fly(const scenario *sc, uint32_t seed, int scen_idx, int run)
{
    pg_params p = cansat_params(sc->turn_rate_max);
    sim_state truth, prev;
    sim_init(&truth, sc, seed);
    flight_init(&f, &g, &p, sc);
    (void)scen_idx;
    (void)run;

    float gps_period = 1.0f / sc->gps_hz;
    float t_gps = 0.0f, t_ctrl = 0.0f;
    float asym = 1.0f, sym = 0.0f;
    prev = truth;
    while (truth.alt > 0.0f) {
        if (truth.t >= t_gps) {
            gps_fix fix;
            sim_gps(&truth, sc, &fix);
            float busy = flight_on_gps(&f, &g, sc, &truth, truth.t, &fix);
#if TRACE
            pg_reference ref = {{NAN, NAN}, {0, 0}, {0, 0}, 0, 0};
            if (f.phase == PHASE_TRACK) {
                pg_trajectory_sample(&f.plan, truth.t, &ref);
            }
            out("TRK,%d,%d,%.2f,%.2f,%.2f,%.2f,%.1f,%.2f,%.2f,%.3f,%.3f,%.2f,%d\n", scen_idx, run,
                (double)truth.t, (double)truth.pos.n, (double)truth.pos.e, (double)truth.alt,
                (double)(truth.psi * RAD2DEG), (double)ref.pos.n, (double)ref.pos.e, (double)asym,
                (double)sym, (double)(busy * 1e3f), (int)f.phase);
#endif
            /* Mientras calcula, vuela con los frenos congelados. */
            for (float tb = 0.0f; tb < busy && truth.alt > 0.0f; tb += SIM_DT) {
                prev = truth;
                sim_step(&truth, sc, asym, sym, SIM_DT);
            }
            while (t_gps <= truth.t) {
                t_gps += gps_period; /* los fixes que llegaron mientras calculaba se pierden */
            }
            t_ctrl = truth.t; /* el controlador corre apenas termina */
        }
        if (truth.alt <= 0.0f) {
            break;
        }
        if (truth.t >= t_ctrl) {
            flight_control(&f, truth.t, &asym, &sym);
            t_ctrl += CTRL_PERIOD;
        }
        prev = truth;
        sim_step(&truth, sc, asym, sym, SIM_DT);
    }

    /* Punto de contacto: interpolación entre los dos últimos pasos. */
    float k = prev.alt / fmaxf(prev.alt - truth.alt, 1e-6f);
    landing l;
    pg_vec2 pos = {prev.pos.n + k * (truth.pos.n - prev.pos.n),
                   prev.pos.e + k * (truth.pos.e - prev.pos.e)};
    l.miss = hypotf(pos.n, pos.e);
    l.t_land = prev.t + k * (truth.t - prev.t);
    l.ground_speed = hypotf(truth.vel.n, truth.vel.e);
    pg_vec2 w = sim_mean_wind(sc, 0.0f);
    float into_wind = (hypotf(w.n, w.e) > 1.0f) ? atan2f(-w.e, -w.n) : p.final_heading;
    l.heading_err = wrap_deg((truth.psi - into_wind) * RAD2DEG);
    return l;
}

static bool flights(void)
{
    out("\n--- 3. Vuelos simulados (%d escenarios x %d corridas, GPS con ruido) ---\n", N_SCENARIOS,
        RUNS);
    out("RUN,escenario,corrida,dist_m,rumbo_err_deg,v_suelo,t_vuelo,t_primer_plan,"
        "plan_ms,plan_it,plan_estado,scp_ms_media,scp_ms_max,replans,replans_ok,replans_eps,"
        "replans_err,replan_ms_media,replan_ms_max,replan_it_media,ctrl_us_media,ctrl_us_max,"
        "wind_us_media,bloqueo_max_ms,bloqueo_total_s,ctrl_perdidos,cross_media_m,cross_max_m,"
        "viento_err\n");

    bool ok = true;
    stat all_miss, all_replan, all_scp, all_ctrl;
    stat_reset(&all_miss);
    stat_reset(&all_replan);
    stat_reset(&all_scp);
    stat_reset(&all_ctrl);
    for (int i = 0; i < N_SCENARIOS; i++) {
        const scenario *sc = &SCENARIOS[i];
        stat miss;
        stat_reset(&miss);
        int far = 0;
        for (int r = 0; r < RUNS; r++) {
            uint32_t c0 = plat_cycles();
            landing l = fly(sc, 1000u * (uint32_t)(i + 1) + (uint32_t)r, i, r);
            float wall_s = plat_cycles_to_us(plat_cycles() - c0) * 1e-6f;
            stat_add(&miss, l.miss);
            stat_add(&all_miss, l.miss);
            if (f.replan_us.n) {
                stat_add(&all_replan, f.replan_us.max);
            }
            if (f.scp_us.n) {
                stat_add(&all_scp, f.scp_us.max);
            }
            if (f.ctrl_us.n) {
                stat_add(&all_ctrl, f.ctrl_us.max);
            }
            if (f.plan_iters == 0) {
                ok = false;
            }
            far += (l.miss > MISS_LIMIT);

            out("RUN,%s,%d,%.2f,%.1f,%.2f,%.1f,%.1f,%.1f,%d,%s,%.2f,%.2f,%d,%d,%d,%d,%.1f,%.1f,"
                "%.1f,%.1f,%.1f,%.1f,%.1f,%.2f,%d,%.2f,%.2f,%.2f\n",
                sc->name, r, (double)l.miss, (double)l.heading_err, (double)l.ground_speed,
                (double)l.t_land, (double)f.t_first_plan, (double)(f.plan_us * 1e-3f),
                f.plan_iters, status_name(f.plan_status), (double)(stat_mean(&f.scp_us) * 1e-3f),
                (double)(f.scp_us.max * 1e-3f), f.replans, f.replans_ok, f.replans_eps,
                f.replans_err, (double)(stat_mean(&f.replan_us) * 1e-3f),
                (double)(f.replans ? f.replan_us.max * 1e-3f : 0.0f),
                (double)stat_mean(&f.replan_iters), (double)stat_mean(&f.ctrl_us),
                (double)f.ctrl_us.max, (double)stat_mean(&f.wind_us),
                (double)(f.block_max * 1e3f), (double)f.block_total, f.ctrl_missed,
                (double)stat_mean(&f.cross_abs), (double)f.cross_abs.max, (double)f.wind_err);
            out("  %-24s #%d  aterrizo a %6.2f m%s, rumbo %+5.0f deg vs contra el viento, "
                "primer plan %.0f ms (%d it), %d re-plans (max %.0f ms), simulado en %.1f s\n",
                sc->name, r, (double)l.miss, l.miss > MISS_LIMIT ? " (!)" : "",
                (double)l.heading_err, (double)(f.plan_us * 1e-3f), f.plan_iters, f.replans,
                (double)(f.replans ? f.replan_us.max * 1e-3f : 0.0f), (double)wall_s);
        }
        out("SUM,%s,%d,%.2f,%.2f,%.2f,%d\n", sc->name, RUNS, (double)stat_mean(&miss),
            (double)miss.min, (double)miss.max, far);
        out("  => %s: distancia media %.2f m (min %.2f, max %.2f), %d de %d a mas de %.0f m\n\n",
            sc->name, (double)stat_mean(&miss), (double)miss.min, (double)miss.max, far, RUNS,
            (double)MISS_LIMIT);
    }

    out("--- Resumen ---\n");
    out("distancia al blanco: media %.2f m, max %.2f m (%u vuelos)\n",
        (double)stat_mean(&all_miss), (double)all_miss.max, (unsigned)all_miss.n);
    out("peor iteracion SCP:  %.1f ms\n", (double)(all_scp.max * 1e-3f));
    if (all_replan.n) {
        out("peor re-plan:        %.1f ms (= %.2f m de altura a 5 m/s, %d ciclos de control)\n",
            (double)(all_replan.max * 1e-3f), (double)(all_replan.max * 1e-6f * 5.0f),
            (int)(all_replan.max * 1e-6f / CTRL_PERIOD));
    }
    out("peor controlador:    %.1f us (periodo %.0f ms)\n", (double)all_ctrl.max,
        (double)(CTRL_PERIOD * 1e3f));
    return ok;
}

int main(void)
{
    plat_init();
    plat_led(1);
    out("\n\n=== micro-parafoil-guidance: banco de pruebas ===\n");
    out("plataforma %s, PG_N=%d, PG_MAX_ITER=%d, RUNS=%d\n", plat_name(), PG_N, PG_MAX_ITER,
        RUNS);

    pg_params p = cansat_params(0.3f);
    uint32_t c0 = plat_cycles();
    pg_status st = pg_guidance_init(&g, &p);
    float init_ms = plat_cycles_to_us(plat_cycles() - c0) * 1e-3f;
    out("pg_guidance_init: %s en %.1f ms\n", status_name(st), (double)init_ms);
    print_memory();
    if (st != PG_OK) {
        out("\nRESULTADO: FALLA (sin memoria para QOCO: probar con un PG_N menor)\n");
        plat_done(0);
        return 1;
    }

    bool ok = cold_plan();
    ok = flights() && ok;

    size_t stack = plat_stack_peak();
    if (stack) {
        out("pila maxima usada:   %u B\n", (unsigned)stack);
    }
    out("heap QOCO pico:      %u B\n", (unsigned)pg_heap_peak());
    out("\nRESULTADO: %s\nFIN\n", ok ? "OK" : "FALLA (algun vuelo sin plan)");
    plat_done(ok);
    return ok ? 0 : 1;
}
