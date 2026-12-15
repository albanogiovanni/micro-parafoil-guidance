# Formulation

[← README](../README.md)

How the method of [Leeman et al. (2023)](https://doi.org/10.1007/s12567-021-00406-z) maps to the
code, and what was changed to run it in single precision.

## Equations

| Paper | Description | Code |
|---|---|---|
| Eq. 2 | air density ρ(z) | `atmosphere.c`: `pg_air_density` |
| Eq. 6 | speeds v(z), r(z) | `atmosphere.c`: `pg_speed_at_altitude` |
| Eq. 7, 9 | descent and flight time | `atmosphere.c`: `pg_time_to_altitude` |
| Eq. 8 | altitude z(t) | `atmosphere.c`: `pg_altitude_at_time` |
| Eq. 11, 13 | turn rate δ and heading ψ | `trajectory.c`: `pg_trajectory_complete` |
| Eq. 14 | linear velocity between nodes | `trajectory.c`: `pg_trajectory_sample` |
| Eq. 16 | smoothness cost | `socp_build.c`: `fill_cost` |
| Eq. 18 | discrete dynamics | `socp_build.c`: `fill_dynamics`; `trajectory.c`: `pg_trajectory_complete` |
| Eq. 24a, 24b | linearization of ‖u‖ = v | `socp_build.c`: `fill_constraints` |
| Eq. 25a, 26a | cost of each stage | `socp_build.c`: `fill_cost`; `guidance.c`: `scp_cost` |
| Eq. 25e | turn rate limit | `socp_build.c`: `fill_constraints` |
| Eq. 29, 30 | controller | `controller.c`: `pg_controller_update` |
| Algorithm 1 | two-stage SCP | `guidance.c`: `pg_guidance_iterate` |
| Sec. 4.2 | replanning | `replan.c`: `pg_replan` |

The full SOCP (variables, cost and constraint order) is described at the top of
[`src/socp_build.c`](../src/socp_build.c).

Two things differ from the paper:

- The first axis points North instead of along the final heading, which is a separate parameter.
- Wind estimation (`wind.c`) is an addition.

## Single precision

The interior-point solver needs these changes to work in `float`:

- **Dimensionless variables.** Velocities are scaled by V = v₀, distances by L = V·Δt, and the cost
  by 1/L. Without this, the cost terms range from about 1e-3 to 1e4 and the solver often fails.
- **Tolerances.** 1e-4, and 1e-2 for inexact solutions. The QOCO defaults are meant for `double`.
- **Nearly feasible solutions.** Far from the target, QOCO sometimes stalls. Its best iterate is
  accepted if the primal residual is below 3e-2 (about 0.5 m/s or 3 m), since any feasible solution
  is a valid SCP step (Lemma 1 of the paper).
- **Regularization.** `kkt_static_reg_P` = 1e-4 and `kkt_static_reg_A` = 1e-3. With the default
  (1e-7) not even the first SOCP is solved. The margin is narrow: changing `kkt_static_reg_A` by a
  factor of 10 makes 15–53 % of the cases fail.
- **No Ruiz scaling.** It scales each cone by its first row, which is empty in the turn rate cones,
  and produces NaN.

With these settings, 179 of 180 Monte Carlo cases (60 initial conditions from Table 2 of the paper
× 3 winds) land within 1 m of the target, and one ends in a solver error. The Monte Carlo code is not
part of this repository.
