/*
 * SCP guidance: Algorithm 1 of the paper.
 *
 *     static pg_guidance g;            // several KB: keep it off the stack
 *     pg_params p;
 *     pg_default_params(&p);
 *     pg_guidance_init(&g, &p);        // the only call that allocates memory
 *
 *     pg_guidance_start(&g, &state, NULL, NULL);
 *     while (pg_guidance_iterate(&g) == PG_RUNNING) {
 *         // Every iteration leaves a usable trajectory (Lemma 1), so the
 *         // loop can stop here when time runs out.
 *     }
 *     pg_guidance_result(&g, &trajectory);
 *
 * Each iteration solves one SOCP with QOCO (formulation in socp_build.c).
 */
#ifndef PG_GUIDANCE_H
#define PG_GUIDANCE_H

#include "pg_types.h"

/* SOCP dimensions (see socp_build.c). */
#define PG_NVAR (4 * PG_N - 2)          /* variables: u_1..u_(N-1), eps, t, x_1..x_(N-1) */
#define PG_NEQ (2 * PG_N - 2)           /* equalities: dynamics of each segment */
#define PG_NLIN (PG_N)                  /* linear inequalities */
#define PG_NSOC (2 * PG_N - 1)          /* second-order cones, all of dimension 3 */
#define PG_NCON (PG_NLIN + 3 * PG_NSOC) /* rows of G */
#define PG_P_NNZ (4 * PG_N - 6)         /* nonzeros of P (upper triangle) */
#define PG_A_NNZ (8 * PG_N - 12)        /* nonzeros of A */
#define PG_G_NNZ (10 * PG_N - 8)        /* nonzeros of G */

typedef struct {
    pg_params params;

    /* Current problem, set by pg_guidance_start */
    pg_vec2 x0;          /* initial position [m] */
    pg_vec2 u0;          /* initial air-relative velocity [m/s] */
    float dt;            /* time between nodes [s] */
    float v[PG_N];       /* v_k, airspeed at each node [m/s] */
    pg_vec2 w[PG_N - 1]; /* w_k, wind displacement over each segment [m] */
    pg_vec2 final_dir;   /* (cos psi_f, sin psi_f) */
    pg_vec2 ubar[PG_N];  /* unit linearization direction (Eq. 24a) */

    /* Iteration state */
    int iter;                /* SCP iterations done */
    int stage;               /* stage of Algorithm 1: 1 or 2 */
    int stage1_iter;         /* iteration at which stage 1 converged, -1 if it has not */
    pg_status status;
    float cost[PG_MAX_ITER]; /* J at each iteration (Eq. 25a) */
    pg_vec2 u[PG_N];         /* last valid solution u_k [m/s] */
    float eps;               /* epsilon of that solution [m/s] */
    int solver_iters;        /* total QOCO iterations since pg_guidance_start */

    /* SOCP in CSC format. The sparsity pattern never changes. */
    float Px[PG_P_NNZ];
    int Pp[PG_NVAR + 1];
    int Pi[PG_P_NNZ];
    float Ax[PG_A_NNZ];
    int Ap[PG_NVAR + 1];
    int Ai[PG_A_NNZ];
    float Gx[PG_G_NNZ];
    int Gp[PG_NVAR + 1];
    int Gi[PG_G_NNZ];
    float c[PG_NVAR];
    float b[PG_NEQ];
    float h[PG_NCON];
    int q[PG_NSOC];

    void *solver; /* QOCOSolver*, allocated by pg_guidance_init */
} pg_guidance;

/* Call once, before anything else. It is the only function that allocates
 * memory (for QOCO).
 * Returns PG_OK, PG_ERROR_INPUT (p out of range) or PG_ERROR_SETUP.
 * Make sure the heap is large enough (see pg_heap.h): QOCO does not check its
 * own allocations, so running out of memory can crash instead of returning
 * PG_ERROR_SETUP. */
pg_status pg_guidance_init(pg_guidance *g, const pg_params *p);

/* Starts a new plan from state s and discards the previous one.
 * s->altitude, s->airspeed and s->sink_rate must be > 0.
 *   wind_disp:   NULL uses the constant wind of s; otherwise PG_N-1 wind
 *                displacements w_k [m], one per segment.
 *   initial_vel: NULL starts from straight flight at the current heading;
 *                otherwise PG_N velocities to linearize around (e.g. the
 *                previous plan).
 * Both arrays are copied. Returns PG_RUNNING or an error. */
pg_status pg_guidance_start(pg_guidance *g, const pg_state *s,
                            const pg_vec2 *wind_disp, const pg_vec2 *initial_vel);

/* Runs one SCP iteration (a single SOCP, bounded time). Returns PG_RUNNING
 * until it finishes with PG_CONVERGED, PG_MAX_ITER_REACHED or
 * PG_ERROR_SOLVER. The last valid solution is kept in every case. */
pg_status pg_guidance_iterate(pg_guidance *g);

/* Copies the last valid solution as a trajectory with t0 = 0. Can be called
 * any time after pg_guidance_start. While g->iter == 0 it is only the initial
 * guess, not a solution. */
void pg_guidance_result(const pg_guidance *g, pg_trajectory *out);

/* Frees the QOCO memory (usually not needed on a microcontroller). */
void pg_guidance_free(pg_guidance *g);

#endif /* PG_GUIDANCE_H */
