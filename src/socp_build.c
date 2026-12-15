/*
 * SOCP of one SCP iteration, in QOCO format:
 *
 *     minimize    1/2 z'Pz + c'z
 *     subject to  Az = b
 *                 h - Gz in K = R+^l x Q3 x ... x Q3
 *
 * This is problem (25)/(26) of the paper: the positions x_k are variables and
 * the dynamics (Eq. 18) are equalities. x0 and u0 are data.
 * Variables: z = [u_1, ..., u_(N-1), eps, t, x_1, ..., x_(N-1)], with
 * t >= ||x_(N-1)||.
 *
 * Cost (Eq. 25a and 26a):
 *     alpha1 * t
 *   + alpha2 * (1 - d'u_(N-1) / v_(N-1))         d: desired final heading
 *   + sum_k ||u_(k+1) - u_k||^2 / (v_k^2 dt)     Eq. 16
 *   + alpha3 * eps                               stage 2 only
 *
 * Equalities, at row 2k + c (segment k, component c: 0 = n, 1 = e):
 *     x_(k+1) - x_k - dt/2 (u_k + u_(k+1)) = w_k, k = 0..N-2   Eq. 25b
 * In segment 0, x0 and u0 move to b.
 *
 * Conic constraints, in the row order of G:
 *   l = N linear:
 *     ubar_k'u_k >= v_k - eps, k = 1..N-1                 Eq. 24a (unit ubar_k)
 *     eps >= 0
 *   2N-1 cones of dimension 3 (s_0 >= ||(s_1, s_2)||):
 *     ||u_k|| <= v_k + eps, k = 1..N-1                    Eq. 24b
 *     ||u_(k+1) - u_k|| <= psi_dot_m v_k dt, k = 0..N-2   Eq. 25e
 *     ||x_(N-1)|| <= t
 * The constraints on u0 are omitted: u0 is fixed and satisfies them.
 *
 * Sparsity: QOCO reads the pattern only once, at setup, so both stages must
 * write the same entries in the same order, explicit zeros included. In stage 1
 * (eps = eps_h fixed) the eps coefficients in G are 0 and eps_h moves to h. In
 * stage 2 they are -1 and eps has cost alpha3.
 *
 * Scaling: float needs numbers of similar size, so everything is dimensionless.
 * Velocities are in units of V = v_0, distances in units of L = V dt, and the
 * cost is divided by L (otherwise alpha1 * t would be ~1e4 against ~1e-3 for
 * the rest). pg_socp_read_solution() converts back to physical units.
 *
 * Two bugs of qoco_update_matrix_data (QOCO v0.3.2) to work around:
 *   - It copies P wrong if a column other than the last has no diagonal entry,
 *     so eps, t and x (no quadratic term) go at the end of z.
 *   - It writes At and Gt swapped. Harmless while Ruiz scaling is disabled
 *     (ruiz_iters = 0); do not enable it without fixing this.
 */
#include "socp_build.h"

/* First row of each cone. */
static int row_norm_cone(int k) { return PG_NLIN + 3 * (k - 1); }         /* k = 1..N-1 */
static int row_turn_cone(int k) { return PG_NLIN + 3 * (PG_N - 1 + k); }  /* k = 0..N-2 */
static int row_final_cone(void) { return PG_NLIN + 3 * (2 * PG_N - 2); }

/* Row of the equality of segment k (k = 0..N-2), component c. */
static int row_dynamics(int k, int c) { return 2 * k + c; }

/* Velocity [m/s] and distance [m] scales. */
static float vel_scale(const pg_guidance *g) { return g->v[0]; }
static float len_scale(const pg_guidance *g) { return g->v[0] * g->dt; }

/* Weight of each segment in the smoothness cost, Eq. 16, with u = V z:
 * ||u_(k+1) - u_k||^2 / (v_k^2 dt) = (V/v_k)^2 / dt * ||z_(k+1) - z_k||^2 */
static float smooth_weight(const pg_guidance *g, int k)
{
    float ratio = vel_scale(g) / g->v[k];
    return ratio * ratio / g->dt;
}

static void fill_cost(pg_guidance *g)
{
    const pg_params *p = &g->params;
    const float V = vel_scale(g);
    int nz = 0;

    /* P: each segment adds 2a to the diagonal of u_k and u_(k+1), and -2a
     * between them (the 2 comes from the 1/2 z'Pz convention). */
    for (int j = 1; j <= PG_N - 1; j++) {
        float a_prev = smooth_weight(g, j - 1);                       /* segment j-1 -> j */
        float a_next = (j <= PG_N - 2) ? smooth_weight(g, j) : 0.0f; /* segment j -> j+1 */
        for (int c = 0; c < 2; c++) {
            g->Pp[PG_COL_U(j, c)] = nz;
            if (j >= 2) { /* coupling with u_(j-1): lower row, goes first */
                g->Pi[nz] = PG_COL_U(j - 1, c);
                g->Px[nz] = -2.0f * a_prev;
                nz++;
            }
            g->Pi[nz] = PG_COL_U(j, c);
            g->Px[nz] = 2.0f * (a_prev + a_next);
            nz++;
        }
    }
    for (int col = PG_COL_EPS; col <= PG_NVAR; col++) {
        g->Pp[col] = nz; /* eps, t and x have no quadratic term */
    }

    for (int i = 0; i < PG_NVAR; i++) {
        g->c[i] = 0.0f;
    }
    /* Segment 0 -> 1: a ||z_1 - u0/V||^2 has the linear part -2a (u0/V)'z_1. */
    float a0 = smooth_weight(g, 0);
    g->c[PG_COL_U(1, 0)] = -2.0f * a0 * g->u0.n / V;
    g->c[PG_COL_U(1, 1)] = -2.0f * a0 * g->u0.e / V;
    /* Final heading: alpha2 * (1 - d'u_(N-1) / v_(N-1)), without the constant. */
    g->c[PG_COL_U(PG_N - 1, 0)] -= p->alpha2 * g->final_dir.n * V / g->v[PG_N - 1];
    g->c[PG_COL_U(PG_N - 1, 1)] -= p->alpha2 * g->final_dir.e * V / g->v[PG_N - 1];
    g->c[PG_COL_EPS] = (g->stage == 1) ? 1.0f : p->alpha3 * V;
    g->c[PG_COL_T] = p->alpha1 * len_scale(g);

    /* Divide the whole cost by L (see the top of the file). */
    const float k = 1.0f / len_scale(g);
    for (int i = 0; i < PG_P_NNZ; i++) {
        g->Px[i] *= k;
    }
    for (int i = 0; i < PG_NVAR; i++) {
        g->c[i] *= k;
    }
}

/* A and b: dynamics of each segment (Eq. 25b), dimensionless:
 *     X_(k+1) - X_k - (U_k + U_(k+1)) / 2 = w_k / L
 * A is constant; b depends on x0, u0 and w. */
static void fill_dynamics(pg_guidance *g)
{
    const float L = len_scale(g);
    int nz = 0;

    /* A, by columns, with increasing rows in each column. */
    for (int j = 1; j <= PG_N - 1; j++) {
        for (int c = 0; c < 2; c++) {
            g->Ap[PG_COL_U(j, c)] = nz;
            g->Ai[nz] = row_dynamics(j - 1, c); /* segment j-1 -> j */
            g->Ax[nz++] = -0.5f;
            if (j <= PG_N - 2) { /* segment j -> j+1 */
                g->Ai[nz] = row_dynamics(j, c);
                g->Ax[nz++] = -0.5f;
            }
        }
    }
    g->Ap[PG_COL_EPS] = nz; /* eps and t are not in the dynamics */
    g->Ap[PG_COL_T] = nz;
    for (int j = 1; j <= PG_N - 1; j++) {
        for (int c = 0; c < 2; c++) {
            g->Ap[PG_COL_X(j, c)] = nz;
            g->Ai[nz] = row_dynamics(j - 1, c); /* x_j ends segment j-1 */
            g->Ax[nz++] = 1.0f;
            if (j <= PG_N - 2) { /* and starts segment j */
                g->Ai[nz] = row_dynamics(j, c);
                g->Ax[nz++] = -1.0f;
            }
        }
    }
    g->Ap[PG_NVAR] = nz;

    /* b: wind of each segment, plus the fixed x0 and u0 in segment 0
     * (X_0 + U_0/2 = (x0 + dt u0/2) / L). */
    for (int k = 0; k < PG_N - 1; k++) {
        g->b[row_dynamics(k, 0)] = g->w[k].n / L;
        g->b[row_dynamics(k, 1)] = g->w[k].e / L;
    }
    g->b[row_dynamics(0, 0)] += (g->x0.n + 0.5f * g->dt * g->u0.n) / L;
    g->b[row_dynamics(0, 1)] += (g->x0.e + 0.5f * g->dt * g->u0.e) / L;
}

static void fill_constraints(pg_guidance *g)
{
    const pg_params *p = &g->params;
    const float V = vel_scale(g);
    const float eps_coef = (g->stage == 1) ? 0.0f : -1.0f;      /* coefficient of eps in G */
    const float eps_fixed = (g->stage == 1) ? p->eps_h : 0.0f;  /* eps moved to h [m/s] */
    int nz = 0;

    /* G, by columns, with increasing rows in each column. */
    for (int j = 1; j <= PG_N - 1; j++) {
        for (int c = 0; c < 2; c++) {
            float ubar = (c == 0) ? g->ubar[j].n : g->ubar[j].e;
            g->Gp[PG_COL_U(j, c)] = nz;
            /* Eq. 24a: -ubar_j'u_j - eps <= -v_j */
            g->Gi[nz] = j - 1;
            g->Gx[nz++] = -ubar;
            /* Eq. 24b: (v_j + eps, u_j) */
            g->Gi[nz] = row_norm_cone(j) + 1 + c;
            g->Gx[nz++] = -1.0f;
            /* Eq. 25e, segment j-1 -> j: (.., u_j - u_(j-1)) */
            g->Gi[nz] = row_turn_cone(j - 1) + 1 + c;
            g->Gx[nz++] = -1.0f;
            /* Eq. 25e, segment j -> j+1: (.., u_(j+1) - u_j) */
            if (j <= PG_N - 2) {
                g->Gi[nz] = row_turn_cone(j) + 1 + c;
                g->Gx[nz++] = 1.0f;
            }
        }
    }
    g->Gp[PG_COL_EPS] = nz;
    for (int k = 1; k <= PG_N - 1; k++) { /* Eq. 24a */
        g->Gi[nz] = k - 1;
        g->Gx[nz++] = eps_coef;
    }
    g->Gi[nz] = PG_N - 1; /* eps >= 0 */
    g->Gx[nz++] = -1.0f;
    for (int k = 1; k <= PG_N - 1; k++) { /* Eq. 24b */
        g->Gi[nz] = row_norm_cone(k);
        g->Gx[nz++] = eps_coef;
    }
    g->Gp[PG_COL_T] = nz;
    g->Gi[nz] = row_final_cone();
    g->Gx[nz++] = -1.0f;
    for (int j = 1; j <= PG_N - 1; j++) { /* (t, x_(N-1)): only the last position */
        for (int c = 0; c < 2; c++) {
            g->Gp[PG_COL_X(j, c)] = nz;
            if (j == PG_N - 1) {
                g->Gi[nz] = row_final_cone() + 1 + c;
                g->Gx[nz++] = -1.0f;
            }
        }
    }
    g->Gp[PG_NVAR] = nz;

    /* h (dimensionless: velocities / V, distances / L) */
    for (int k = 1; k <= PG_N - 1; k++) {
        g->h[k - 1] = (-g->v[k] + eps_fixed) / V; /* Eq. 24a */
    }
    g->h[PG_N - 1] = 0.0f; /* eps >= 0 */
    for (int k = 1; k <= PG_N - 1; k++) { /* Eq. 24b */
        int r = row_norm_cone(k);
        g->h[r] = (g->v[k] + eps_fixed) / V;
        g->h[r + 1] = 0.0f;
        g->h[r + 2] = 0.0f;
    }
    for (int k = 0; k <= PG_N - 2; k++) { /* Eq. 25e; the fixed u0 enters at k = 0 */
        int r = row_turn_cone(k);
        g->h[r] = p->turn_rate_max * g->v[k] * g->dt / V;
        g->h[r + 1] = (k == 0) ? -g->u0.n / V : 0.0f;
        g->h[r + 2] = (k == 0) ? -g->u0.e / V : 0.0f;
    }
    int r = row_final_cone(); /* t and x_(N-1) are variables: no fixed part */
    g->h[r] = 0.0f;
    g->h[r + 1] = 0.0f;
    g->h[r + 2] = 0.0f;

    for (int i = 0; i < PG_NSOC; i++) {
        g->q[i] = 3;
    }
}

void pg_socp_fill(pg_guidance *g)
{
    fill_cost(g);
    fill_dynamics(g);
    fill_constraints(g);
}

void pg_socp_read_solution(pg_guidance *g, const float *z)
{
    const float V = vel_scale(g);
    for (int j = 1; j < PG_N; j++) {
        g->u[j].n = V * z[PG_COL_U(j, 0)];
        g->u[j].e = V * z[PG_COL_U(j, 1)];
    }
    g->eps = (g->stage == 1) ? g->params.eps_h : V * z[PG_COL_EPS];
}
