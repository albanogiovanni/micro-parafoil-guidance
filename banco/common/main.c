/*
 * Banco de pruebas de micro-parafoil-guidance. El mismo código corre en la PC
 * y en cada placa (ports/): el simulador del vuelo (sim.c), el software de
 * vuelo con la guía (flight.c) y las mediciones.
 *
 *   0. Plataforma y potencia de cálculo (cpu_bench.c).
 *   1. Memoria: heap de QOCO, tamaño de los structs.
 *   2. Planes en frío: el CanSat de la guía original y el escenario del paper
 *      (el del notebook de la referencia, ver docs/informe_pg_n.md). Tiempo y costo
 *      de cada iteración SCP, trayectoria, y mediana de COLD_REPEAT planes.
 *   3. Vuelos completos simulados: varios escenarios x RUNS corridas con
 *      ruido distinto. El tiempo de cálculo medido se le descuenta al vuelo:
 *      mientras la guía calcula, el vehículo sigue volando con los frenos
 *      congelados, igual que en vuelo real.
 *
 * Las líneas "PLAT,", "CPU,", "MEM,", "ITER,", "TRAJ,", "COLD,", "RUN,",
 * "SUM," y "TRK," son CSV para tools/capture.py; el resto es para leer.
 */
#include <math.h>
#include <stdbool.h>

#include "cpu_bench.h"
#include "flight.h"
#include "out.h"
#include "pg_heap.h"
#include "qoco_iters.h"
#include "platform.h"
#include "ref_wind.h"
#include "sim.h"

#ifndef RUNS
#define RUNS 3
#endif
#ifndef TRACE
#define TRACE 0
#endif

#define SIM_DT 0.01f   /* paso del simulador [s] */
#ifndef COLD_REPEAT
#define COLD_REPEAT 5  /* repeticiones de cada plan en frío (la PC usa 20) */
#endif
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

/* Parámetros de la guía para el CanSat (ver docs/guide.md). */
static pg_params cansat_params(float turn_rate_max)
{
    pg_params p;
    pg_default_params(&p);
    p.turn_rate_max = turn_rate_max;
    p.alpha3 = 10.0f; /* airspeed < 10 m/s: ver "Parameters" en docs/guide.md */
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
    out("MEM,sizeof_guidance,%u\n", (unsigned)sizeof(pg_guidance));
    out("MEM,sizeof_trajectory,%u\n", (unsigned)sizeof(pg_trajectory));
    out("MEM,heap_qoco,%u\n", (unsigned)pg_heap_peak());
    out("MEM,heap_libre,%u\n", (unsigned)plat_heap_free());
}

/* --- 2. Planes en frío ----------------------------------------------------- */

/* Viento del escenario del paper remuestreado a PG_N-1 tramos: se interpola el
 * desplazamiento acumulado en los nodos nuevos y se vuelve a diferenciar
 * (lo mismo que hay que hacer con el notebook para cambiarle N). */
static void paper_wind(pg_vec2 *w)
{
    if (PG_N - 1 == REF_WIND_SEGMENTS) { /* la malla original: tal cual */
        for (int k = 0; k < REF_WIND_SEGMENTS; k++) {
            w[k].n = REF_WIND[k][0];
            w[k].e = REF_WIND[k][1];
        }
        return;
    }
    /* En double: el SCP es sensible a diferencias de 1e-5 m en el viento. */
    double acc_n[REF_WIND_SEGMENTS + 1], acc_e[REF_WIND_SEGMENTS + 1];
    acc_n[0] = acc_e[0] = 0.0;
    for (int k = 0; k < REF_WIND_SEGMENTS; k++) {
        acc_n[k + 1] = acc_n[k] + (double)REF_WIND[k][0];
        acc_e[k + 1] = acc_e[k] + (double)REF_WIND[k][1];
    }
    double prev_n = 0.0, prev_e = 0.0;
    for (int j = 1; j < PG_N; j++) {
        double x = (double)(j * REF_WIND_SEGMENTS) / (double)(PG_N - 1);
        int k = (int)x;
        if (k > REF_WIND_SEGMENTS - 1) {
            k = REF_WIND_SEGMENTS - 1;
        }
        double a = x - (double)k;
        double cn = acc_n[k] + a * (acc_n[k + 1] - acc_n[k]);
        double ce = acc_e[k] + a * (acc_e[k + 1] - acc_e[k]);
        w[j - 1].n = (float)(cn - prev_n);
        w[j - 1].e = (float)(ce - prev_e);
        prev_n = cn;
        prev_e = ce;
    }
}

static pg_trajectory cold_traj; /* ~1 KB: mejor fuera de la pila */

/* Resuelve el plan COLD_REPEAT veces. Saca cada iteración de la primera vez
 * (ITER), la trayectoria (TRAJ) y un resumen con la mediana del tiempo (COLD). */
static bool cold_plan(const char *name, const char *desc, const pg_params *p, const pg_state *s,
                      const pg_vec2 *wind)
{
    out("\n--- 2. Plan en frio: %s (%s) ---\n", name, desc);
    g.params = *p;
    float total[COLD_REPEAT];
    pg_status st = PG_ERROR_INPUT;
    int stage1_iters = 0; /* iteraciones hasta converger la etapa 1 (0: no convergió) */
    int qoco_total = 0;
    for (int r = 0; r < COLD_REPEAT; r++) {
        uint64_t c0 = plat_cycles();
        st = pg_guidance_start(&g, s, wind, NULL);
        stage1_iters = 0;
        qoco_total = 0;
        while (st == PG_RUNNING) {
            int stage = g.stage;
            uint64_t c1 = plat_cycles();
            st = pg_guidance_iterate(&g);
            float us = plat_cycles_to_us(plat_cycles() - c1);
            int qoco = qoco_iters_last(&g);
            qoco_total += qoco;
            if (stage == 1 && g.stage == 2) {
                stage1_iters = g.iter;
            }
            if (r == 0 && g.iter > 0 && st != PG_ERROR_SOLVER) {
                out("ITER,%s,%d,%d,%.6g,%d,%.1f\n", name, g.iter, stage,
                    (double)g.cost[g.iter - 1], qoco, (double)us);
            }
        }
        total[r] = plat_cycles_to_us(plat_cycles() - c0) * 1e-3f;
        if (g.iter == 0) {
            out("COLD,%s,%d,%s,0\n", name, PG_N, status_name(st));
            return false;
        }
    }
    pg_guidance_result(&g, &cold_traj);
    for (int i = 1; i < COLD_REPEAT; i++) { /* orden por inserción, para la mediana */
        float x = total[i];
        int j = i - 1;
        for (; j >= 0 && total[j] > x; j--) {
            total[j + 1] = total[j];
        }
        total[j + 1] = x;
    }

    const pg_trajectory *tr = &cold_traj;
    float max_turn = 0.0f;
    for (int k = 0; k < PG_N; k++) {
        float turn = tr->turn_rate[k < PG_N - 1 ? k : PG_N - 2];
        max_turn = fmaxf(max_turn, fabsf(turn));
        out("TRAJ,%s,%d,%.3f,%.3f,%.3f,%.4f,%.4f,%.4f,%.5f\n", name, k,
            (double)(tr->dt * (float)k), (double)tr->pos[k].n, (double)tr->pos[k].e,
            (double)tr->vel[k].n, (double)tr->vel[k].e, (double)tr->airspeed[k], (double)turn);
    }
    pg_vec2 land = tr->pos[PG_N - 1];
    float herr = wrap_deg((tr->heading[PG_N - 1] - p->final_heading) * RAD2DEG);
    float med = total[COLD_REPEAT / 2];
    out("COLD,%s,%d,%s,%d,%d,%d,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.2f,%.4f,%.3f,%.2f,%.3f\n", name,
        PG_N, status_name(st), g.iter, stage1_iters, qoco_total, (double)med,
        (double)total[0], (double)total[COLD_REPEAT - 1], (double)land.n, (double)land.e,
        (double)hypotf(land.n, land.e), (double)herr, (double)tr->eps,
        (double)(max_turn / p->turn_rate_max), (double)pg_trajectory_end_time(tr),
        (double)tr->dt);
    out("  %s, %d iteraciones SCP (%.1f ms c/u), plan completo %.1f ms (mediana de %d), "
        "aterriza a %.2f m, rumbo %+.1f deg\n",
        status_name(st), g.iter, (double)(med / (float)g.iter), (double)med, COLD_REPEAT,
        (double)hypotf(land.n, land.e), (double)herr);
    return true;
}

static bool cold_plans(void)
{
    /* CanSat de la guía 9.2: 40 m N, 60 m E, 500 m, viento 4 m/s al Este. */
    pg_params p = cansat_params(0.3f);
    p.final_heading = atan2f(-4.0f, -0.0f); /* contra el viento: Oeste */
    pg_state s = {{40.0f, 60.0f}, 0.0f, 500.0f, 8.0f, 5.0f, {0.0f, 4.0f}};
    bool ok = cold_plan("cansat", "40 m N, 60 m E, 500 m, viento 4 m/s", &p, &s, NULL);

    /* Paper (celda 0 del notebook): parámetros por defecto (Tabla 2), aterrizar
     * hacia el Este, y viento variable por tramo. */
    static pg_vec2 wind[PG_N - 1];
    paper_wind(wind);
    pg_default_params(&p);
    pg_state sp = {{400.0f, 400.0f}, 0.0f, 1200.0f, 18.5f, 7.9f, {0.0f, 0.0f}};
    ok = cold_plan("paper", "400 m N, 400 m E, 1200 m, viento variable", &p, &sp, wind) && ok;
    return ok;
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
            uint64_t c0 = plat_cycles();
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

int bench_main(void)
{
    plat_init();
    plat_led(1);
    out("\n\n=== micro-parafoil-guidance: banco de pruebas ===\n");
    out("plataforma %s, PG_N=%d, PG_MAX_ITER=%d, RUNS=%d\n", plat_name(), PG_N, PG_MAX_ITER,
        RUNS);
    out("PLAT,placa,%s\n", plat_name());
    out("PLAT,cpu,%s\n", plat_cpu());
    out("PLAT,mhz,%u\n", (unsigned)plat_cpu_mhz());
    out("PLAT,ram_kb,%u\n", (unsigned)plat_ram_kb());
    out("PLAT,compilador,%s\n", __VERSION__);
    out("PLAT,pg_n,%d\n", PG_N);
    out("PLAT,runs,%d\n", RUNS);
    out("PLAT,cold_repeat,%d\n", COLD_REPEAT);

    out("\n--- 0. Potencia de calculo ---\n");
    if (!cpu_bench_run()) {
        out("sin memoria para los buffers del benchmark\n");
    }

    pg_params p = cansat_params(0.3f);
    uint64_t c0 = plat_cycles();
    pg_status st = pg_guidance_init(&g, &p);
    float init_ms = plat_cycles_to_us(plat_cycles() - c0) * 1e-3f;
    out("pg_guidance_init: %s en %.1f ms\n", status_name(st), (double)init_ms);
    print_memory();
    if (st != PG_OK) {
        out("SETUP,%s\n", status_name(st));
        out("\nRESULTADO: FALLA (sin memoria para QOCO: probar con un PG_N menor)\nFIN\n");
        plat_done(0);
        return 1;
    }

    bool ok = cold_plans();
    ok = flights() && ok;

    out("MEM,pila_max,%u\n", (unsigned)plat_stack_peak());
    out("MEM,heap_qoco_pico,%u\n", (unsigned)pg_heap_peak());
    out("\nRESULTADO: %s\nFIN\n", ok ? "OK" : "FALLA (algun plan o vuelo sin solucion)");
    plat_done(ok);
    return ok ? 0 : 1;
}
