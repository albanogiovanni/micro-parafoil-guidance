#include <math.h>

#include "pg_atmosphere.h"
#include "sim.h"

/* Mismo modelo de densidad que la guía (los valores por defecto del paper). */
static pg_params atmosphere(void)
{
    pg_params p;
    pg_default_params(&p);
    return p;
}

static float rand_uniform(uint32_t *state)
{
    uint32_t x = *state; /* xorshift32 */
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *state = x;
    return ((float)(x >> 8) + 0.5f) * (1.0f / 16777216.0f); /* (0, 1) */
}

static float rand_gauss(uint32_t *state)
{
    float u1 = rand_uniform(state);
    float u2 = rand_uniform(state);
    return sqrtf(-2.0f * logf(u1)) * cosf(6.2831853f * u2);
}

pg_vec2 sim_mean_wind(const scenario *sc, float z)
{
    float k = 1.0f - sc->shear * (1.0f - fmaxf(z, 0.0f) / sc->alt0);
    pg_vec2 w = {sc->wind0.n * k, sc->wind0.e * k};
    return w;
}

void sim_init(sim_state *s, const scenario *sc, uint32_t seed)
{
    s->t = 0.0f;
    s->pos = sc->pos0;
    s->alt = sc->alt0;
    s->psi = sc->heading0;
    s->rate = 0.0f;
    s->gust.n = 0.0f;
    s->gust.e = 0.0f;
    s->rng = seed ? seed : 1u;
    s->wind = sim_mean_wind(sc, s->alt);
    s->vel.n = sc->airspeed0 * cosf(s->psi) + s->wind.n;
    s->vel.e = sc->airspeed0 * sinf(s->psi) + s->wind.e;
    s->sink = sc->sink0;
}

void sim_step(sim_state *s, const scenario *sc, float brake_asym, float brake_sym, float dt)
{
    static pg_params atm;
    static int atm_ready = 0;
    if (!atm_ready) {
        atm = atmosphere();
        atm_ready = 1;
    }

    /* Ráfagas: proceso de Gauss-Markov de primer orden en cada eje. */
    if (sc->gust_sigma > 0.0f) {
        float a = expf(-dt / sc->gust_tau);
        float b = sc->gust_sigma * sqrtf(1.0f - a * a);
        s->gust.n = a * s->gust.n + b * rand_gauss(&s->rng);
        s->gust.e = a * s->gust.e + b * rand_gauss(&s->rng);
    }
    pg_vec2 w = sim_mean_wind(sc, s->alt);
    s->wind.n = w.n + s->gust.n;
    s->wind.e = w.e + s->gust.e;

    /* Frenos: el simétrico frena el avance y aumenta un poco el descenso. */
    float z = fmaxf(s->alt, 0.0f);
    float v = pg_speed_at_altitude(&atm, sc->airspeed0, sc->alt0, z) * (1.0f - 0.25f * brake_sym);
    s->sink = pg_speed_at_altitude(&atm, sc->sink0, sc->alt0, z) * (1.0f + 0.10f * brake_sym);

    float target = fmaxf(-1.0f, fminf(1.0f, brake_asym)) * sc->turn_rate_max;
    s->rate += (target - s->rate) * (1.0f - expf(-dt / sc->turn_tau));
    s->psi += s->rate * dt;

    s->vel.n = v * cosf(s->psi) + s->wind.n;
    s->vel.e = v * sinf(s->psi) + s->wind.e;
    s->pos.n += s->vel.n * dt;
    s->pos.e += s->vel.e * dt;
    s->alt -= s->sink * dt;
    s->t += dt;
}

void sim_gps(sim_state *s, const scenario *sc, gps_fix *out)
{
    out->pos.n = s->pos.n + sc->gps_pos_sigma * rand_gauss(&s->rng);
    out->pos.e = s->pos.e + sc->gps_pos_sigma * rand_gauss(&s->rng);
    out->alt = s->alt + sc->gps_alt_sigma * rand_gauss(&s->rng);
    out->vel.n = s->vel.n + sc->gps_vel_sigma * rand_gauss(&s->rng);
    out->vel.e = s->vel.e + sc->gps_vel_sigma * rand_gauss(&s->rng);
    out->vel_down = s->sink + sc->gps_vel_sigma * rand_gauss(&s->rng);
}
