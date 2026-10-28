/*
 * Guía SCP: Algoritmo 1 del paper.
 *
 * Uso:
 *     static pg_guidance g;            // ocupa unos KB: mejor estática que en la pila
 *     pg_params p;
 *     pg_default_params(&p);
 *     pg_guidance_init(&g, &p);        // única vez que se pide memoria (para QOCO)
 *
 *     pg_guidance_start(&g, &state, NULL, NULL);
 *     while (pg_guidance_iterate(&g) == PG_RUNNING) {
 *         // Cada iteración ya deja una trayectoria usable (Lema 1 del paper):
 *         // si se acaba el tiempo se puede cortar acá.
 *     }
 *     pg_guidance_result(&g, &trajectory);
 *
 * Cada iteración resuelve un SOCP con QOCO (formulación en socp_build.c).
 */
#ifndef PG_GUIDANCE_H
#define PG_GUIDANCE_H

#include "pg_types.h"

/* Tamaño del SOCP de cada iteración (ver socp_build.c). */
#define PG_NVAR (4 * PG_N - 2)          /* variables: u_1..u_(N-1), eps, t, x_1..x_(N-1) */
#define PG_NEQ (2 * PG_N - 2)           /* igualdades: la dinámica de cada tramo */
#define PG_NLIN (PG_N)                  /* desigualdades lineales */
#define PG_NSOC (2 * PG_N - 1)          /* conos de segundo orden, todos de dimensión 3 */
#define PG_NCON (PG_NLIN + 3 * PG_NSOC) /* filas de G */
#define PG_P_NNZ (4 * PG_N - 6)         /* no ceros de P (triángulo superior) */
#define PG_A_NNZ (8 * PG_N - 12)        /* no ceros de A */
#define PG_G_NNZ (10 * PG_N - 8)        /* no ceros de G */

typedef struct {
    pg_params params;

    /* Problema actual (lo arma pg_guidance_start) */
    pg_vec2 x0;          /* posición inicial [m] */
    pg_vec2 u0;          /* velocidad inicial respecto del aire [m/s] */
    float dt;            /* paso entre nodos [s] */
    float v[PG_N];       /* v_k, velocidad respecto del aire en cada nodo [m/s] */
    pg_vec2 w[PG_N - 1]; /* w_k, desplazamiento por viento en cada tramo [m] */
    pg_vec2 final_dir;   /* (cos psi_f, sin psi_f) */
    pg_vec2 ubar[PG_N];  /* dirección unitaria de linealización (Ec. 24a) */

    /* Estado de la iteración */
    int iter;                /* iteraciones SCP hechas */
    int stage;               /* etapa del Algoritmo 1: 1 o 2 */
    int stage1_iter;         /* iteración en la que convergió la etapa 1 (-1 si todavía no) */
    pg_status status;
    float cost[PG_MAX_ITER]; /* J de cada iteración (Ec. 25a) */
    pg_vec2 u[PG_N];         /* última solución válida u_k [m/s] */
    float eps;               /* epsilon de esa solución [m/s] */
    int solver_iters;        /* iteraciones de QOCO sumadas desde pg_guidance_start */

    /* SOCP en formato CSC (columnas comprimidas). El patrón no cambia. */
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

    void *solver; /* QOCOSolver*, reservado en pg_guidance_init */
} pg_guidance;

/* Se llama una vez, antes que cualquier otra. Es la única función que pide
 * memoria dinámica (para QOCO).
 * Devuelve PG_OK, PG_ERROR_INPUT (p fuera de rango) o PG_ERROR_SETUP (falta
 * memoria). */
pg_status pg_guidance_init(pg_guidance *g, const pg_params *p);

/* Empieza un plan nuevo desde el estado s (descarta el anterior).
 * s->altitude, s->airspeed y s->sink_rate tienen que ser > 0.
 *   wind_disp:   NULL usa el viento constante de s; si no, PG_N-1
 *                desplazamientos por viento w_k [m], uno por tramo.
 *   initial_vel: NULL arranca volando recto con el rumbo actual; si no, PG_N
 *                velocidades para linealizar (p. ej. el plan anterior).
 * Los arrays se copian. Devuelve PG_RUNNING o un error. */
pg_status pg_guidance_start(pg_guidance *g, const pg_state *s,
                            const pg_vec2 *wind_disp, const pg_vec2 *initial_vel);

/* Hace una iteración SCP (un solo SOCP, tiempo acotado). Devuelve PG_RUNNING
 * mientras falte converger, y después PG_CONVERGED, PG_MAX_ITER_REACHED o
 * PG_ERROR_SOLVER. En cualquier caso pg_guidance_result da la última solución
 * válida. */
pg_status pg_guidance_iterate(pg_guidance *g);

/* Copia la última solución válida como trayectoria (t0 = 0). Se puede
 * llamar en cualquier momento después de pg_guidance_start. */
void pg_guidance_result(const pg_guidance *g, pg_trajectory *out);

/* Libera la memoria de QOCO (en un MCU normalmente no hace falta). */
void pg_guidance_free(pg_guidance *g);

#endif /* PG_GUIDANCE_H */
