# User guide

[← README](../README.md)

The examples show complete programs: [`plan.c`](../examples/plan.c) and
[`closed_loop.c`](../examples/closed_loop.c). Each function is documented in its header in
[`include/`](../include).

## Inputs

Units are SI and angles are in radians. Each plan starts from a `pg_state`:

| Field | Description |
|---|---|
| `pos` | metres North (`n`) and East (`e`) of the landing point |
| `altitude` | metres above the landing point |
| `heading` | from true North, clockwise, relative to the air |
| `airspeed` | horizontal speed relative to the air |
| `sink_rate` | positive down |
| `wind` | where the air is going, not where it comes from |

`altitude`, `airspeed` and `sink_rate` must be positive.

**Position.** Convert latitude and longitude (in radians) to metres, subtracting in `double`:

```c
s.pos.n = (float)((lat - target_lat) * 6371000.0);
s.pos.e = (float)((lon - target_lon) * 6371000.0 * cos(target_lat));
```

**Heading and airspeed.** GPS velocity includes the wind, so remove it:

```c
pg_vec2 air = {gps_vel.n - wind.n, gps_vel.e - wind.e};
s.heading = atan2f(air.e, air.n);
s.airspeed = hypotf(air.n, air.e);
```

**Wind.** Call `pg_wind_update()` with every GPS velocity sample. It only works while turning, so fly
a full circle before the first plan. Choose `forget` so that its memory, about `1 / (1 - forget)`
samples, covers that circle.

## Measuring your vehicle

Measure these in flight, with the payload you will use:

- **Turn rate:** hold full asymmetric brake and time one full turn of the heading:
  `turn_rate_max = 2π / time`, in rad/s. Use the slower side. This is the value for
  `pg_controller_params`; use a lower one in `pg_params` (`closed_loop.c` uses 75 %).
- **Sink rate:** altitude lost divided by time, in steady straight flight.
- **Airspeed:** `airspeed` of `pg_wind_estimator` after a full circle.

Sink rate and airspeed change with altitude: `pg_state` needs the values at the current one.
`pg_speed_at_altitude()` converts them.

## Planning

```c
pg_status st = pg_guidance_start(&g, &s, NULL, NULL);
while (st == PG_RUNNING) {
    st = pg_guidance_iterate(&g);
}
if (g.iter > 0) {
    pg_guidance_result(&g, &plan);
    plan.t0 = now;
}
```

- **Check `plan.eps`**, even after `PG_CONVERGED`. Near zero, the plan is flyable. At several m/s, it
  needs speeds the vehicle does not have: the target is out of reach or `alpha3` is too small.
- **Slow vehicles:** keep `alpha3 > alpha2 / final airspeed`. The default is only valid above 10 m/s;
  use `alpha3 = 10` for 5 to 10 m/s.
- **Final heading:** set `g.params.final_heading` before each plan. To land into the wind, use
  `atan2f(-wind.e, -wind.n)`.

## Flight loop

Run the controller at 5 to 20 Hz, and replan when needed:

```c
if (pg_replan_needed(&rp, &plan, now, s.pos)) {
    pg_trajectory next;
    st = pg_replan(&g, &rp, &s, &plan, now, &next);
    if ((st == PG_CONVERGED || st == PG_MAX_ITER_REACHED) && next.eps < 1.0f) {
        plan = next;
    }
}
pg_controller_update(&cp, &plan, now, s.pos, s.heading, &out);
set_brakes(out.brake_asym, out.brake_sym); /* your actuators */
```

`pg_replan()` blocks while it iterates. The controller assumes that the turn rate is proportional to
`brake_asym`.

## From brakes to servos

`brake_asym` goes from -1 to 1 and is positive to the right, so it pulls the right brake. `brake_sym`
pulls both. To get each brake from 0 (released) to 1 (full):

```c
float sym = fminf(out.brake_sym, 1.0f - fabsf(out.brake_asym)); /* turning has priority */
float right = sym + fmaxf(out.brake_asym, 0.0f);
float left = sym + fmaxf(-out.brake_asym, 0.0f);
```

Full brake is the servo travel you used to measure `turn_rate_max`; keep it short of a stall. Check
the direction of each servo on the ground.

## Parameters

| `pg_params` | Default | Description |
|---|---|---|
| `final_heading` | π/2 (East) | desired final heading |
| `turn_rate_max` | 0.14 | maximum turn rate; set it below the real one to leave margin for control |
| `alpha1`, `alpha2`, `alpha3` | 100, 10, 1 | weights of final distance, final heading and `eps` |
| `eps_h` | 0.1 | fixed `eps` of the first stage |
| `eps_cost` | 0.01 | cost change for convergence |
| `max_iter` | 50 | maximum iterations |
| `rho_ch`, `rho_cz`, `rho_ce` | 1.225, 2.256e-5, 4.2559 | air density model |

| `pg_controller_params` | Default | Description |
|---|---|---|
| `k_heading` | 0.5 | turn rate per rad of heading error |
| `k_cross` | 0.002 | turn rate per metre of lateral error |
| `k_along` | 0.01 | symmetric brake per metre ahead of the plan |
| `sym_brake_max` | 0.5 | maximum symmetric brake |
| `turn_rate_max` | 0.14 | measured turn rate at full brake |

| `pg_replan_params` | Default | Description |
|---|---|---|
| `period` | 10 | seconds between replans |
| `max_deviation` | 30 | replan earlier beyond this distance |
| `min_time_to_go` | 15 | no replanning in the last seconds |
| `max_iter` | 15 | maximum iterations per replan |

The controller gains are a starting point: tune them on the real vehicle.

## Embedded targets

| Nodes | `pg_guidance` | Heap |
|---|---|---|
| `PG_N=31` (default) | 9.7 KB | 102 KB |
| `PG_N=21` | 6.6 KB | 69 KB |

For a Cortex-M4F with 128 KB of RAM:

```sh
make clean
make -j CC=arm-none-eabi-gcc AR=arm-none-eabi-ar PG_N=21 \
     CFLAGS="-O2 -mcpu=cortex-m4 -mthumb -mfloat-abi=hard -mfpu=fpv4-sp-d16"
```

- Compile your program with the same `-DPG_N` as the library. A mismatch links without errors but
  fails at run time.
- Declare `pg_guidance` as `static`, and reserve enough heap: running out of memory during
  initialization can crash.
- Measure `pg_guidance_iterate()` on your target to choose `max_iter`.

## Troubleshooting

| Symptom | Likely cause |
|---|---|
| `PG_ERROR_INPUT` | `altitude`, `airspeed` or `sink_rate` not positive, or invalid parameters |
| `PG_ERROR_SOLVER` | rare numerical failure far from the target; keep the last plan and retry |
| Wind never valid | not enough turning, or `min_spread` too high |
| Constant landing offset | wrong target, wind sign or heading reference |
| Oscillation | `k_heading` or `k_cross` too high |
