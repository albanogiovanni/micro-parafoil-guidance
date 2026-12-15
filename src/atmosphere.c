/*
 * Vertical model (paper Sec. 2.3).
 *
 * Lift equals weight, so rho * v^2 is constant and every speed scales with
 * sqrt(rho(z0)/rho(z)). With rho(z) = ch * (1 - z*cz)^ce this gives powers of
 * (1 - z*cz), a number very close to 1. To keep precision in float, powers are
 * computed as exp(x * log1p(..)) and their differences with expm1.
 */
#include <math.h>

#include "pg_atmosphere.h"

float pg_air_density(const pg_params *p, float z)
{
    return p->rho_ch * expf(p->rho_ce * log1pf(-z * p->rho_cz));
}

float pg_speed_at_altitude(const pg_params *p, float speed0, float z0, float z)
{
    /* sqrt(rho(z0) / rho(z)) = ((1 - z0*cz) / (1 - z*cz))^(ce/2) */
    float log_ratio = log1pf(-z0 * p->rho_cz) - log1pf(-z * p->rho_cz);
    return speed0 * expf(0.5f * p->rho_ce * log_ratio);
}

float pg_time_to_altitude(const pg_params *p, float sink0, float z0, float z)
{
    /* Integral of dz / r(z) with r(z) = sink0 * sqrt(rho(z0)/rho(z)) (Eq. 7):
     *   t = (b^cf - a^cf) / (sink0 * cf * cz * a^(ce/2))
     * with a = 1 - z0*cz, b = 1 - z*cz, cf = ce/2 + 1. Since a^cf / a^(ce/2) = a:
     *   t = a * expm1(cf * (ln b - ln a)) / (sink0 * cf * cz) */
    float cf = 0.5f * p->rho_ce + 1.0f;
    float a = 1.0f - z0 * p->rho_cz;
    float log_ratio = log1pf(-z * p->rho_cz) - log1pf(-z0 * p->rho_cz);
    return a * expm1f(cf * log_ratio) / (sink0 * cf * p->rho_cz);
}

float pg_altitude_at_time(const pg_params *p, float sink0, float z0, float t)
{
    /* Inverse of pg_time_to_altitude (Eq. 8):
     *   ln(b/a) = log1p(t * sink0 * cf * cz / a) / cf
     *   z = (1 - b) / cz = z0 - a * expm1(ln(b/a)) / cz */
    float cf = 0.5f * p->rho_ce + 1.0f;
    float a = 1.0f - z0 * p->rho_cz;
    float log_ratio = log1pf(t * sink0 * cf * p->rho_cz / a) / cf;
    return z0 - a * expm1f(log_ratio) / p->rho_cz;
}
