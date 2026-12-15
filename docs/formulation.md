# Formulation

[← README](../README.md)

How the method of [Leeman et al. (2023)](https://doi.org/10.1007/s12567-021-00406-z) maps to the
code.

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

The full SOCP is described at the top of [`src/socp_build.c`](../src/socp_build.c). Unlike the paper,
the first axis points North instead of along the final heading. Wind estimation (`wind.c`) is an
addition.
