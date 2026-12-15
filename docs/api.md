# API reference

[← README](../README.md)

Units are SI and angles are in radians. See the [conventions](guide.md#2-conventions). The caller
owns every struct.

## Guidance: `pg_guidance.h`

| Function | Description |
|---|---|
| `pg_default_params(p)` | fills `pg_params` with the values of the paper (declared in `pg_types.h`) |
| `pg_guidance_init(g, p)` | call once; the only function that allocates memory |
| `pg_guidance_start(g, s, wind_disp, initial_vel)` | starts a plan from state `s`; the last two can be `NULL` |
| `pg_guidance_iterate(g)` | runs one SCP iteration |
| `pg_guidance_result(g, out)` | copies the last valid solution, with `t0 = 0` |
| `pg_guidance_free(g)` | frees the solver memory |

While `g.iter == 0`, `pg_guidance_result()` returns the initial guess, not a solution.

### `pg_params`

| Field | Default | Description |
|---|---|---|
| `final_heading` | π/2 (East) | desired final heading [rad] |
| `turn_rate_max` | 0.14 | maximum turn rate [rad/s] |
| `alpha1` | 100 | weight of the final distance to the target |
| `alpha2` | 10 | weight of the final heading |
| `alpha3` | 1 | weight of the velocity slack; keep it above `alpha2 / final airspeed` |
| `eps_h` | 0.1 | fixed velocity slack of stage 1 [m/s] |
| `eps_cost` | 0.01 | convergence threshold on the cost change |
| `max_iter` | 50 | maximum SCP iterations, up to `PG_MAX_ITER` |
| `rho_ch`, `rho_cz`, `rho_ce` | 1.225, 2.256e-5, 4.2559 | air density model |

### `pg_state`

| Field | Description |
|---|---|
| `pos` | position relative to the target [m] |
| `heading` | heading of the air-relative velocity [rad] |
| `altitude` | altitude above the target [m], > 0 |
| `airspeed` | horizontal airspeed [m/s], > 0 |
| `sink_rate` | sink rate [m/s], > 0 |
| `wind` | wind vector [m/s] |

### `pg_status`

| Value | Meaning |
|---|---|
| `PG_OK` | success |
| `PG_RUNNING` | not converged yet, iterate again |
| `PG_CONVERGED` | converged; check `eps` before using the plan |
| `PG_MAX_ITER_REACHED` | iteration limit reached; the last solution is usable |
| `PG_ERROR_INPUT` | invalid parameters or state |
| `PG_ERROR_SETUP` | solver not initialized |
| `PG_ERROR_SOLVER` | the solver failed; the previous solution is kept |

## Trajectory: `pg_trajectory.h`

| Function | Description |
|---|---|
| `pg_trajectory_sample(tr, t, ref)` | reference at time `t`, clamped to both ends |
| `pg_trajectory_end_time(tr)` | predicted landing time |
| `pg_trajectory_complete(tr)` | rebuilds positions, headings and turn rates from the velocities |

### `pg_trajectory`

| Field | Description |
|---|---|
| `t0`, `dt` | time of the first node and time between nodes [s] |
| `pos[k]` | position [m] |
| `vel[k]` | air-relative velocity [m/s] |
| `airspeed[k]` | airspeed [m/s] |
| `heading[k]` | heading [rad] |
| `turn_rate[k]` | turn rate between nodes `k` and `k + 1` [rad/s] |
| `wind_disp[k]` | wind displacement between nodes `k` and `k + 1` [m] |
| `eps` | velocity slack [m/s]; near zero if the plan is flyable |

## Controller: `pg_controller.h`

| Function | Description |
|---|---|
| `pg_controller_default_params(p)` | default gains |
| `pg_controller_update(p, tr, t, pos, heading, out)` | computes the brake commands |

### `pg_controller_params`

| Field | Default | Description |
|---|---|---|
| `k_heading` | 0.5 | turn rate per rad of heading error [1/s] |
| `k_cross` | 0.002 | turn rate per metre of cross-track error [rad/(s·m)] |
| `k_along` | 0.01 | symmetric brake per metre ahead of the reference [1/m] |
| `sym_brake_max` | 0.5 | maximum symmetric brake |
| `turn_rate_max` | 0.14 | turn rate at full asymmetric brake [rad/s] |

### `pg_controller_output`

| Field | Description |
|---|---|
| `turn_rate_cmd` | commanded turn rate [rad/s] |
| `brake_asym` | asymmetric brake, -1 to 1, positive = right turn |
| `brake_sym` | symmetric brake, 0 to 1 |
| `cross_track` | lateral error [m], positive = right of the reference |
| `along_track` | longitudinal error [m], positive = ahead |

## Replanning: `pg_replan.h`

| Function | Description |
|---|---|
| `pg_replan_default_params(p)` | default values |
| `pg_replan_needed(p, current, t_now, pos)` | true if it is time to replan |
| `pg_replan(g, p, s, current, t_now, out)` | replans from `s`, warm-started from `current` |

### `pg_replan_params`

| Field | Default | Description |
|---|---|---|
| `period` | 10 | time between replans [s] |
| `max_deviation` | 30 | replan earlier beyond this distance [m] |
| `min_time_to_go` | 15 | no replanning with less time left [s] |
| `max_iter` | 15 | maximum SCP iterations per replan |

## Wind: `pg_wind.h`

| Function | Description |
|---|---|
| `pg_wind_init(w, forget, min_spread)` | resets the estimator |
| `pg_wind_update(w, ground_vel)` | adds a sample; true if the estimate changed |

Results are in `w.valid`, `w.wind` and `w.airspeed`.

## Atmosphere: `pg_atmosphere.h`

| Function | Description |
|---|---|
| `pg_air_density(p, z)` | air density at altitude `z` [kg/m³] |
| `pg_speed_at_altitude(p, speed0, z0, z)` | speed at `z` given the speed at `z0` |
| `pg_time_to_altitude(p, sink0, z0, z)` | time to descend from `z0` to `z` |
| `pg_altitude_at_time(p, sink0, z0, t)` | altitude after descending for `t` seconds |

## Memory: `pg_heap.h`

| Function | Description |
|---|---|
| `pg_heap_in_use()` | bytes allocated now |
| `pg_heap_peak()` | maximum bytes allocated at once |
| `pg_heap_reset_peak()` | resets the peak to the current use |

## Compile-time options: `pg_config.h`

| Macro | Default | Description |
|---|---|---|
| `PG_N` | 31 | trajectory nodes, at least 4 |
| `PG_MAX_ITER` | 50 | upper bound for `pg_params.max_iter` |
