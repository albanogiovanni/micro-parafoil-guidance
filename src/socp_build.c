/*
 * SOCP de una iteración SCP, en el formato de QOCO:
 *
 *     minimizar   1/2 z'Pz + c'z
 *     sujeto a    Az = b
 *                 h - Gz pertenece a K = R+^l x Q3 x ... x Q3
 *
 * Es el problema (25)/(26) del paper: las posiciones x_k son variables y la
 * dinámica (Ec. 18) entra como igualdades. x0 y u0 son datos.
 * Variables: z = [u_1, ..., u_(N-1), eps, t, x_1, ..., x_(N-1)], con
 * t >= ||x_(N-1)||.
 *
 * Costo (Ec. 25a y 26a):
 *     alpha1 * t
 *   + alpha2 * (1 - d'u_(N-1) / v_(N-1))         d: rumbo final deseado
 *   + sum_k ||u_(k+1) - u_k||^2 / (v_k^2 dt)     Ec. 16
 *   + alpha3 * eps                               solo en la etapa 2
 *
 * Igualdades, en la fila 2k + c (tramo k, componente c: 0 = n, 1 = e):
 *     x_(k+1) - x_k - dt/2 (u_k + u_(k+1)) = w_k, k = 0..N-2   Ec. 25b
 * En el tramo 0, x0 y u0 pasan a b.
 *
 * Restricciones cónicas, en el orden de las filas de G:
 *   l = N lineales:
 *     ubar_k'u_k >= v_k - eps, k = 1..N-1                 Ec. 24a (ubar_k unitario)
 *     eps >= 0
 *   2N-1 conos de dimensión 3 (s_0 >= ||(s_1, s_2)||):
 *     ||u_k|| <= v_k + eps, k = 1..N-1                    Ec. 24b
 *     ||u_(k+1) - u_k|| <= psi_dot_m v_k dt, k = 0..N-2   Ec. 25e
 *     ||x_(N-1)|| <= t
 * Las restricciones de u0 se omiten: u0 está fijo y las cumple solo.
 *
 * Etapa 1 (eps = eps_h fijo): para no cambiar el patrón de G entre etapas,
 * los coeficientes de eps en G valen 0 y eps_h pasa a h. En la etapa 2 valen
 * -1 y eps tiene costo alpha3.
 *
 * Escala: en float hacen falta números de tamaño parecido, así que todo va
 * sin dimensiones. Velocidades en unidades de V = v_0, distancias en unidades
 * de L = V dt, y el costo dividido por L (sin eso alpha1 * t pesaría ~1e4
 * frente a ~1e-3 del resto). pg_socp_read_solution() vuelve a unidades físicas.
 *
 * Dos bugs de qoco_update_matrix_data (QOCO v0.3.2) que hay que respetar:
 *   - Copia mal P si una columna que no es la última no tiene diagonal: por
 *     eso eps, t y x (sin término cuadrático) van al final de z.
 *   - Escribe At y Gt al revés. No afecta mientras Ruiz esté desactivado
 *     (ruiz_iters = 0); no activarlo sin corregir esto.
 */
#include "socp_build.h"

/* Fila del primer elemento de cada cono. */
static int row_norm_cone(int k) { return PG_NLIN + 3 * (k - 1); }         /* k = 1..N-1 */
static int row_turn_cone(int k) { return PG_NLIN + 3 * (PG_N - 1 + k); }  /* k = 0..N-2 */
static int row_final_cone(void) { return PG_NLIN + 3 * (2 * PG_N - 2); }

/* Fila de la igualdad del tramo k (k = 0..N-2), componente c. */
static int row_dynamics(int k, int c) { return 2 * k + c; }

/* Escalas de velocidad [m/s] y de distancia [m]. */
static float vel_scale(const pg_guidance *g) { return g->v[0]; }
static float len_scale(const pg_guidance *g) { return g->v[0] * g->dt; }

/* Peso de cada tramo en el costo de suavidad, Ec. 16, con u = V z:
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

    /* P: cada tramo suma 2a en la diagonal de u_k y de u_(k+1) y -2a entre
     * ellos (el 2 viene de la convención 1/2 z'Pz). */
    for (int j = 1; j <= PG_N - 1; j++) {
        float a_prev = smooth_weight(g, j - 1);                       /* tramo j-1 -> j */
        float a_next = (j <= PG_N - 2) ? smooth_weight(g, j) : 0.0f; /* tramo j -> j+1 */
        for (int c = 0; c < 2; c++) {
            g->Pp[PG_COL_U(j, c)] = nz;
            if (j >= 2) { /* acople con u_(j-1): fila menor, va primero */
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
        g->Pp[col] = nz; /* eps, t y x no tienen término cuadrático */
    }

    /* c */
    for (int i = 0; i < PG_NVAR; i++) {
        g->c[i] = 0.0f;
    }
    /* Tramo 0 -> 1: a ||z_1 - u0/V||^2 tiene la parte lineal -2a (u0/V)'z_1. */
    float a0 = smooth_weight(g, 0);
    g->c[PG_COL_U(1, 0)] = -2.0f * a0 * g->u0.n / V;
    g->c[PG_COL_U(1, 1)] = -2.0f * a0 * g->u0.e / V;
    /* Rumbo final: alpha2 * (1 - d'u_(N-1) / v_(N-1)); la constante no cuenta. */
    g->c[PG_COL_U(PG_N - 1, 0)] -= p->alpha2 * g->final_dir.n * V / g->v[PG_N - 1];
    g->c[PG_COL_U(PG_N - 1, 1)] -= p->alpha2 * g->final_dir.e * V / g->v[PG_N - 1];
    g->c[PG_COL_EPS] = (g->stage == 1) ? 1.0f : p->alpha3 * V;
    g->c[PG_COL_T] = p->alpha1 * len_scale(g);

    /* Todo el costo dividido por L (ver el comentario del principio). */
    const float k = 1.0f / len_scale(g);
    for (int i = 0; i < PG_P_NNZ; i++) {
        g->Px[i] *= k;
    }
    for (int i = 0; i < PG_NVAR; i++) {
        g->c[i] *= k;
    }
}

/* A y b: la dinámica de cada tramo (Ec. 25b), sin dimensiones:
 *     X_(k+1) - X_k - (U_k + U_(k+1)) / 2 = w_k / L
 * A no cambia entre iteraciones; b depende de x0, u0 y w. */
static void fill_dynamics(pg_guidance *g)
{
    const float L = len_scale(g);
    int nz = 0;

    /* A, columna por columna. Las filas de cada columna van en orden creciente. */
    for (int j = 1; j <= PG_N - 1; j++) {
        for (int c = 0; c < 2; c++) {
            g->Ap[PG_COL_U(j, c)] = nz;
            g->Ai[nz] = row_dynamics(j - 1, c); /* tramo j-1 -> j */
            g->Ax[nz++] = -0.5f;
            if (j <= PG_N - 2) { /* tramo j -> j+1 */
                g->Ai[nz] = row_dynamics(j, c);
                g->Ax[nz++] = -0.5f;
            }
        }
    }
    g->Ap[PG_COL_EPS] = nz; /* eps y t no aparecen en la dinámica */
    g->Ap[PG_COL_T] = nz;
    for (int j = 1; j <= PG_N - 1; j++) {
        for (int c = 0; c < 2; c++) {
            g->Ap[PG_COL_X(j, c)] = nz;
            g->Ai[nz] = row_dynamics(j - 1, c); /* x_j es el final del tramo j-1 */
            g->Ax[nz++] = 1.0f;
            if (j <= PG_N - 2) { /* y el comienzo del tramo j */
                g->Ai[nz] = row_dynamics(j, c);
                g->Ax[nz++] = -1.0f;
            }
        }
    }
    g->Ap[PG_NVAR] = nz;

    /* b: el viento de cada tramo; en el tramo 0 entran además x0 y u0 fijos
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
    const float eps_coef = (g->stage == 1) ? 0.0f : -1.0f;      /* coeficiente de eps en G */
    const float eps_fixed = (g->stage == 1) ? p->eps_h : 0.0f;  /* eps que pasa a h [m/s] */
    int nz = 0;

    /* G, columna por columna. Las filas de cada columna van en orden creciente. */
    for (int j = 1; j <= PG_N - 1; j++) {
        for (int c = 0; c < 2; c++) {
            float ubar = (c == 0) ? g->ubar[j].n : g->ubar[j].e;
            g->Gp[PG_COL_U(j, c)] = nz;
            /* Ec. 24a: -ubar_j'u_j - eps <= -v_j */
            g->Gi[nz] = j - 1;
            g->Gx[nz++] = -ubar;
            /* Ec. 24b: (v_j + eps, u_j) */
            g->Gi[nz] = row_norm_cone(j) + 1 + c;
            g->Gx[nz++] = -1.0f;
            /* Ec. 25e, tramo j-1 -> j: (.., u_j - u_(j-1)) */
            g->Gi[nz] = row_turn_cone(j - 1) + 1 + c;
            g->Gx[nz++] = -1.0f;
            /* Ec. 25e, tramo j -> j+1: (.., u_(j+1) - u_j) */
            if (j <= PG_N - 2) {
                g->Gi[nz] = row_turn_cone(j) + 1 + c;
                g->Gx[nz++] = 1.0f;
            }
        }
    }
    g->Gp[PG_COL_EPS] = nz;
    for (int k = 1; k <= PG_N - 1; k++) { /* Ec. 24a */
        g->Gi[nz] = k - 1;
        g->Gx[nz++] = eps_coef;
    }
    g->Gi[nz] = PG_N - 1; /* eps >= 0 */
    g->Gx[nz++] = -1.0f;
    for (int k = 1; k <= PG_N - 1; k++) { /* Ec. 24b */
        g->Gi[nz] = row_norm_cone(k);
        g->Gx[nz++] = eps_coef;
    }
    g->Gp[PG_COL_T] = nz;
    g->Gi[nz] = row_final_cone();
    g->Gx[nz++] = -1.0f;
    for (int j = 1; j <= PG_N - 1; j++) { /* (t, x_(N-1)): solo la última posición */
        for (int c = 0; c < 2; c++) {
            g->Gp[PG_COL_X(j, c)] = nz;
            if (j == PG_N - 1) {
                g->Gi[nz] = row_final_cone() + 1 + c;
                g->Gx[nz++] = -1.0f;
            }
        }
    }
    g->Gp[PG_NVAR] = nz;

    /* h (sin dimensiones: velocidades / V, distancias / L) */
    for (int k = 1; k <= PG_N - 1; k++) {
        g->h[k - 1] = (-g->v[k] + eps_fixed) / V; /* Ec. 24a */
    }
    g->h[PG_N - 1] = 0.0f; /* eps >= 0 */
    for (int k = 1; k <= PG_N - 1; k++) { /* Ec. 24b */
        int r = row_norm_cone(k);
        g->h[r] = (g->v[k] + eps_fixed) / V;
        g->h[r + 1] = 0.0f;
        g->h[r + 2] = 0.0f;
    }
    for (int k = 0; k <= PG_N - 2; k++) { /* Ec. 25e; en k = 0 entra el u0 fijo */
        int r = row_turn_cone(k);
        g->h[r] = p->turn_rate_max * g->v[k] * g->dt / V;
        g->h[r + 1] = (k == 0) ? -g->u0.n / V : 0.0f;
        g->h[r + 2] = (k == 0) ? -g->u0.e / V : 0.0f;
    }
    int r = row_final_cone(); /* t y x_(N-1) son variables: sin parte fija */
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
