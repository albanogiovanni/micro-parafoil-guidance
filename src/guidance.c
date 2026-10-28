/*
 * Guía SCP: Algoritmo 1 del paper.
 *
 * Cada iteración resuelve el SOCP de socp_build.c linealizado alrededor de
 * la solución anterior (ubar). Hay dos etapas, y cada una termina cuando
 * |J_i - J_(i-1)| < eps_cost:
 *   1) eps fijo en eps_h (Ec. 25); se evalúa desde la tercera iteración;
 *   2) eps libre y penalizado con alpha3 (Ec. 26).
 */
#include <math.h>
#include <string.h>

#include "amd.h"
#include "qoco.h"

#include "pg_atmosphere.h"
#include "pg_guidance.h"
#include "pg_trajectory.h"
#include "socp_build.h"

/* QOCO tiene que estar compilado en float (qoco_config.h) para compartir arrays. */
typedef char pg_assert_qoco_float[(sizeof(QOCOFloat) == sizeof(float)) ? 1 : -1];
typedef char pg_assert_qoco_int[(sizeof(QOCOInt) == sizeof(int)) ? 1 : -1];

void pg_default_params(pg_params *p)
{
    p->rho_ch = 1.225f;
    p->rho_cz = 2.256e-5f;
    p->rho_ce = 4.2559f;
    p->turn_rate_max = 0.14f;
    p->eps_h = 0.1f;
    p->eps_cost = 0.01f;
    p->alpha1 = 100.0f;
    p->alpha2 = 10.0f;
    p->alpha3 = 1.0f;
    p->max_iter = 50;
    p->final_heading = 1.57079633f; /* pi/2: aterrizar mirando al Este */
}

/* Si QOCO se estanca (pasa en float, lejos del blanco), su mejor iteración se
 * usa igual cuando el residuo primal es menor que esto (~0.5 m/s o ~3 m):
 * una solución factible ya es un paso válido de SCP (Lema 1). */
#define PG_MAX_PRIMAL_RESIDUAL 3e-2f

/* Ajustes de QOCO para float (los de fábrica son para double).
 * Se eligieron con un Monte Carlo: ver docs/formulation.md. */
static void solver_settings(QOCOSettings *s)
{
    set_default_settings(s);
    s->max_iters = 100;
    s->abstol = 1e-4f;
    s->reltol = 1e-4f;
    s->abstol_inacc = 1e-2f;
    s->reltol_inacc = 1e-2f;
    /* La KKT está mal condicionada (las posiciones no tienen término
     * cuadrático). Margen angosto: con reg_A x10 o /10 falla mucho más. */
    s->kkt_static_reg_P = 1e-4f;
    s->kkt_static_reg_A = 1e-3f;
    s->kkt_static_reg_G = 1e-7f;
    s->kkt_dynamic_reg = 1e-7f;
    s->max_ir_iters = 5;
    s->ir_tol = 1e-5f;
}

/* Discretiza el problema a partir del estado (Sec. 2.3 y 3.1.2). */
static pg_status discretize(pg_guidance *g, const pg_state *s, const pg_vec2 *wind_disp)
{
    const pg_params *p = &g->params;
    if (!(s->altitude > 0.0f) || !(s->airspeed > 0.0f) || !(s->sink_rate > 0.0f)) {
        return PG_ERROR_INPUT;
    }

    float tf = pg_time_to_altitude(p, s->sink_rate, s->altitude, 0.0f); /* Ec. 9 */
    g->dt = tf / (float)(PG_N - 1);
    for (int k = 0; k < PG_N; k++) {
        float z = pg_altitude_at_time(p, s->sink_rate, s->altitude, (float)k * g->dt); /* Ec. 8 */
        g->v[k] = pg_speed_at_altitude(p, s->airspeed, s->altitude, z);                /* Ec. 6 */
    }
    for (int k = 0; k < PG_N - 1; k++) {
        if (wind_disp != NULL) {
            g->w[k] = wind_disp[k];
        } else {
            g->w[k].n = s->wind.n * g->dt;
            g->w[k].e = s->wind.e * g->dt;
        }
    }
    g->x0 = s->pos;
    g->u0.n = s->airspeed * cosf(s->heading);
    g->u0.e = s->airspeed * sinf(s->heading);
    g->final_dir.n = cosf(p->final_heading);
    g->final_dir.e = sinf(p->final_heading);
    return PG_OK;
}

/* Trayectoria inicial: dirección de linealización ubar y u_k = v_k * ubar_k.
 * Sin initial_vel se vuela recto con el rumbo actual (Sec. 3.2.4). */
static void initial_guess(pg_guidance *g, const pg_vec2 *initial_vel)
{
    pg_vec2 dir0 = {g->u0.n / g->v[0], g->u0.e / g->v[0]};
    for (int k = 0; k < PG_N; k++) {
        pg_vec2 d = dir0;
        if (initial_vel != NULL && k > 0) {
            float norm = hypotf(initial_vel[k].n, initial_vel[k].e);
            if (norm > 1e-3f) {
                d.n = initial_vel[k].n / norm;
                d.e = initial_vel[k].e / norm;
            }
        }
        g->ubar[k] = d;
        g->u[k].n = g->v[k] * d.n;
        g->u[k].e = g->v[k] * d.e;
    }
    g->u[0] = g->u0;
}

/* Costo J de la solución actual (Ec. 25a, más alpha3 * eps en la etapa 2). */
static float scp_cost(const pg_guidance *g)
{
    const pg_params *p = &g->params;
    pg_vec2 xf = g->x0; /* Ec. 18 sumada */
    float smooth = 0.0f;
    for (int k = 0; k < PG_N - 1; k++) {
        xf.n += 0.5f * g->dt * (g->u[k].n + g->u[k + 1].n) + g->w[k].n;
        xf.e += 0.5f * g->dt * (g->u[k].e + g->u[k + 1].e) + g->w[k].e;
        float dn = g->u[k + 1].n - g->u[k].n;
        float de = g->u[k + 1].e - g->u[k].e;
        smooth += (dn * dn + de * de) / (g->v[k] * g->v[k] * g->dt);
    }
    const pg_vec2 uf = g->u[PG_N - 1];
    float heading = 1.0f - (g->final_dir.n * uf.n + g->final_dir.e * uf.e) / g->v[PG_N - 1];
    float cost = p->alpha1 * hypotf(xf.n, xf.e) + p->alpha2 * heading + smooth;
    if (g->stage == 2) {
        cost += p->alpha3 * g->eps;
    }
    return cost;
}

pg_status pg_guidance_init(pg_guidance *g, const pg_params *p)
{
    memset(g, 0, sizeof(*g));
    if (p->max_iter < 1 || p->max_iter > PG_MAX_ITER || !(p->turn_rate_max > 0.0f) ||
        !(p->eps_h > 0.0f) || !(p->eps_cost > 0.0f)) {
        return PG_ERROR_INPUT;
    }
    g->params = *p;

    /* Un problema cualquiera, solo para darle a QOCO el patrón de las matrices. */
    const pg_state nominal = {{500.0f, 500.0f}, 0.0f, 1000.0f, 15.0f, 5.0f, {0.0f, 0.0f}};
    discretize(g, &nominal, NULL);
    initial_guess(g, NULL);
    g->stage = 1;
    pg_socp_fill(g);

    /* AMD pide memoria por su cuenta: que use el mismo contador (heap.c). */
    SuiteSparse_config_malloc_func_set(qoco_custom_malloc);
    SuiteSparse_config_calloc_func_set(qoco_custom_calloc);
    SuiteSparse_config_free_func_set(qoco_custom_free);

    QOCOSolver *solver = qoco_malloc(sizeof(QOCOSolver));
    if (solver == NULL) {
        return PG_ERROR_SETUP;
    }
    QOCOSettings settings;
    solver_settings(&settings);
    QOCOCscMatrix P, A, G;
    qoco_set_csc(&P, PG_NVAR, PG_NVAR, PG_P_NNZ, g->Px, g->Pp, g->Pi);
    qoco_set_csc(&A, PG_NEQ, PG_NVAR, PG_A_NNZ, g->Ax, g->Ap, g->Ai);
    qoco_set_csc(&G, PG_NCON, PG_NVAR, PG_G_NNZ, g->Gx, g->Gp, g->Gi);
    QOCOInt err = qoco_setup(solver, PG_NVAR, PG_NCON, PG_NEQ, &P, g->c, &A, g->b, &G, g->h,
                             PG_NLIN, PG_NSOC, g->q, &settings);
    if (err != QOCO_NO_ERROR) {
        qoco_free(solver);
        return PG_ERROR_SETUP;
    }
    g->solver = solver;
    g->status = PG_OK;
    return PG_OK;
}

pg_status pg_guidance_start(pg_guidance *g, const pg_state *s,
                            const pg_vec2 *wind_disp, const pg_vec2 *initial_vel)
{
    if (g->solver == NULL) {
        return PG_ERROR_SETUP;
    }
    pg_status st = discretize(g, s, wind_disp);
    if (st != PG_OK) {
        g->status = st;
        return st;
    }
    initial_guess(g, initial_vel);
    g->eps = g->params.eps_h;
    g->iter = 0;
    g->solver_iters = 0;
    g->stage = 1;
    g->stage1_iter = -1;
    g->status = PG_RUNNING;
    return g->status;
}

pg_status pg_guidance_iterate(pg_guidance *g)
{
    if (g->status != PG_RUNNING) {
        return g->status;
    }
    QOCOSolver *solver = (QOCOSolver *)g->solver;

    /* QOCO cambia sus ajustes cuando se estanca: se restauran en cada SOCP. */
    QOCOSettings settings;
    solver_settings(&settings);
    qoco_update_settings(solver, &settings);
    pg_socp_fill(g);
    qoco_update_matrix_data(solver, g->Px, g->Ax, g->Gx);
    qoco_update_vector_data(solver, g->c, g->b, g->h);
    QOCOInt result = qoco_solve(solver);
    g->solver_iters += solver->sol->iters;
    bool usable = result == QOCO_SOLVED || result == QOCO_SOLVED_INACCURATE ||
                  (isfinite(solver->sol->pres) && solver->sol->pres < PG_MAX_PRIMAL_RESIDUAL);
    if (!usable) {
        g->status = PG_ERROR_SOLVER; /* se conserva la solución anterior */
        return g->status;
    }

    /* Guardar la solución y linealizar alrededor de ella (ubar = u / ||u||). */
    pg_socp_read_solution(g, solver->sol->x);
    for (int j = 1; j < PG_N; j++) {
        float norm = hypotf(g->u[j].n, g->u[j].e);
        if (norm > 1e-3f) {
            g->ubar[j].n = g->u[j].n / norm;
            g->ubar[j].e = g->u[j].e / norm;
        }
    }

    /* Convergencia */
    int i = g->iter;
    g->cost[i] = scp_cost(g);
    g->iter++;
    float change = (i > 0) ? fabsf(g->cost[i] - g->cost[i - 1]) : INFINITY;
    if (g->stage == 2 && change < g->params.eps_cost) {
        g->status = PG_CONVERGED;
    } else if (g->stage == 1 && i > 1 && change < g->params.eps_cost) {
        g->stage = 2; /* el próximo SOCP ya es el de la Ec. 26 */
        g->stage1_iter = i;
    }
    if (g->status == PG_RUNNING && g->iter >= g->params.max_iter) {
        g->status = PG_MAX_ITER_REACHED;
    }
    return g->status;
}

void pg_guidance_result(const pg_guidance *g, pg_trajectory *out)
{
    out->t0 = 0.0f;
    out->dt = g->dt;
    out->eps = g->eps;
    out->pos[0] = g->x0;
    for (int k = 0; k < PG_N; k++) {
        out->vel[k] = g->u[k];
        out->airspeed[k] = g->v[k];
    }
    for (int k = 0; k < PG_N - 1; k++) {
        out->wind_disp[k] = g->w[k];
    }
    pg_trajectory_complete(out);
}

void pg_guidance_free(pg_guidance *g)
{
    if (g->solver != NULL) {
        qoco_cleanup((QOCOSolver *)g->solver); /* también libera el struct del solver */
        g->solver = NULL;
    }
}
