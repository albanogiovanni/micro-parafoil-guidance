# User guide

[← README](../README.md)

1. [Build](#1-build)
2. [Conventions](#2-conventions)
3. [Input state](#3-input-state)
4. [Wind](#4-wind)
5. [Planning](#5-planning)
6. [Flight loop](#6-flight-loop)
7. [Embedded targets](#7-embedded-targets)
8. [Troubleshooting](#8-troubleshooting)

## 1. Build

```sh
make -j                 # build/libparafoil_guidance.a
make -j PG_N=21         # fewer nodes: less RAM and less time per iteration
make -j PG_MAX_ITER=30  # upper bound for SCP iterations
make examples
make clean
```

Link your program with:

```sh
cc -std=c99 -O2 -Iinclude main.c build/libparafoil_guidance.a -lm
```

> **Important:** `PG_N` and `PG_MAX_ITER` change struct sizes. Compile your program with the same
> `-DPG_N=...` and `-DPG_MAX_ITER=...` as the library. A mismatch links without errors and fails at
> run time.

Run `make clean` after changing `CC` or `CFLAGS`.

## 2. Conventions

| Quantity | Convention |
|---|---|
| Position | horizontal plane in metres, **origin at the landing point**, `n` = North, `e` = East |
| Altitude | metres above the landing point |
| Heading | radians from true North, clockwise, **relative to the air** |
| Airspeed | horizontal speed relative to the air |
| Turn rate | rad/s, positive = right |
| Sink rate | m/s, positive down |
| Wind | m/s, **where the air is going**, not where it comes from |

The library does not handle latitude and longitude. For distances of a few kilometres, a local
flat approximation is enough. Subtract in `double`, since `float` loses the fine decimals:

```c
#define EARTH_RADIUS 6371000.0
#define DEG2RAD (3.14159265358979 / 180.0)

pg_vec2 geo_to_ne(double lat, double lon, double target_lat, double target_lon)
{
    pg_vec2 p;
    p.n = (float)((lat - target_lat) * DEG2RAD * EARTH_RADIUS);
    p.e = (float)((lon - target_lon) * DEG2RAD * EARTH_RADIUS * cos(target_lat * DEG2RAD));
    return p;
}
```

## 3. Input state

Every plan starts from a `pg_state`, with all values at the current altitude:

| Field | Source |
|---|---|
| `pos` | GPS position converted to metres |
| `altitude` | GPS or barometer, minus the target altitude in the same reference |
| `sink_rate` | GPS down velocity or filtered barometer derivative |
| `wind` | wind estimator ([section 4](#4-wind)) |
| `heading`, `airspeed` | GPS velocity minus wind |

`altitude`, `airspeed` and `sink_rate` must be greater than zero.

GPS measures ground velocity, which includes the wind. Remove it to get the air-relative values:

```c
pg_vec2 air = {gps_vel.n - wind.n, gps_vel.e - wind.e};
s.heading = atan2f(air.e, air.n);
s.airspeed = hypotf(air.n, air.e);
```

Air density is not an input: the library uses a standard model to compute how the speeds change
on the way down.

## 4. Wind

`pg_wind` fits a circle to the GPS velocity samples. Its center is the wind and its radius is the
airspeed.

```c
pg_wind_estimator we;
pg_wind_init(&we, 0.98f, 2.0f);

/* on every GPS sample */
pg_wind_update(&we, gps_vel);
if (we.valid) {
    /* use we.wind and we.airspeed */
}
```

- **The parafoil must turn.** In straight flight the estimator keeps its last value. Fly a full
  circle before the first plan: a wrong wind can put the target out of reach.
- `forget` sets the memory, about `1 / (1 - forget)` samples. It should cover a full turn.
- `min_spread` is the minimum spread of the samples in m/s. Lower it for slow vehicles.

## 5. Planning

```c
pg_status st = pg_guidance_start(&g, &s, NULL, NULL);
while (st == PG_RUNNING) {
    st = pg_guidance_iterate(&g);
}
if (g.iter > 0) {
    pg_guidance_result(&g, &plan);
    plan.t0 = now; /* the result starts at t0 = 0: move it to your clock */
}
```

Each call to `pg_guidance_iterate()` solves one SOCP and leaves a usable plan, so the loop can stop
early. See [`examples/plan.c`](../examples/plan.c) for a complete program.

**Final heading.** Set it before each plan, normally into the wind:

```c
g.params.final_heading = atan2f(-wind.e, -wind.n);
```

**Check `plan.eps`.** It is the velocity slack of the plan. Near zero, the plan is flyable. At
several m/s, the plan relies on speeds the vehicle does not have, even if the status is
`PG_CONVERGED`. Either the target is out of reach or `alpha3` is too small.

**Slow vehicles.** Keep `alpha3 > alpha2 / final airspeed`, with some margin. The defaults only
satisfy this above 10 m/s. For 5 to 10 m/s, use `alpha3 = 10`.

**Reachable area.** In the remaining flight time `tf` the wind moves the vehicle `wind * tf`, and it
can fly at most `airspeed * tf` through the air. A target is roughly reachable if:

```c
float tf = pg_time_to_altitude(&g.params, s.sink_rate, s.altitude, 0.0f);
float dn = s.pos.n + s.wind.n * tf;
float de = s.pos.e + s.wind.e * tf;
bool reachable = hypotf(dn, de) < 0.8f * s.airspeed * tf; /* 0.8: margin for turns */
```

**Wind profile.** To use a different wind at each segment, pass `PG_N - 1` displacements in metres
(wind × segment time) as the third argument of `pg_guidance_start()`. The segment time is
`tf / (PG_N - 1)`.

## 6. Flight loop

| Task | Typical rate | Functions |
|---|---|---|
| Wind estimation | every GPS sample | `pg_wind_update` |
| Control | 5–20 Hz | `pg_controller_update` |
| Replanning | when needed | `pg_replan_needed`, `pg_replan` |

```c
if (pg_replan_needed(&rp, &plan, now, s.pos)) {
    pg_trajectory next;
    st = pg_replan(&g, &rp, &s, &plan, now, &next);
    if ((st == PG_CONVERGED || st == PG_MAX_ITER_REACHED) && next.eps < 1.0f) {
        plan = next; /* otherwise keep the previous plan */
    }
}

pg_controller_output out;
pg_controller_update(&cp, &plan, now, s.pos, s.heading, &out);
set_brakes(out.brake_asym, out.brake_sym);
```

- Use the same clock for `plan.t0`, the controller and replanning.
- `pg_replan()` blocks for up to `rp.max_iter` iterations and always uses the constant wind of the
  state.
- The controller assumes that the turn rate is proportional to `brake_asym`. Set its
  `turn_rate_max` to the measured rate at full brake, and use a lower one in `pg_params` (for
  example 75 %) to leave margin for corrections.
- Mapping the brake commands to actuators is up to your application.

[`examples/closed_loop.c`](../examples/closed_loop.c) runs the whole sequence against a simple
simulator.

## 7. Embedded targets

Cross-compile for a Cortex-M4F:

```sh
make clean
make -j CC=arm-none-eabi-gcc AR=arm-none-eabi-ar PG_N=21 \
     CFLAGS="-O2 -mcpu=cortex-m4 -mthumb -mfloat-abi=hard -mfpu=fpv4-sp-d16"
```

- **RAM:** see the table in the [README](../README.md#memory). Declare `pg_guidance` as `static`.
- **Heap:** only `pg_guidance_init()` allocates. Reserve enough heap in the linker script and check
  the real use with `pg_heap_peak()`. If memory runs out, initialization may crash instead of
  returning an error.
- **Time:** measure one `pg_guidance_iterate()` on your target and choose `max_iter` from it. The
  vehicle keeps descending while it computes.

## 8. Troubleshooting

| Symptom | Likely cause |
|---|---|
| `plan.eps` of several m/s | target out of reach, or `alpha3` too small ([section 5](#5-planning)) |
| `PG_ERROR_INPUT` | `altitude`, `airspeed` or `sink_rate` not positive, or parameters out of range |
| `PG_ERROR_SOLVER` | rare numerical failure, usually far from the target; keep the last plan and retry later |
| Wind never valid | not enough turning, or `min_spread` too high |
| Constant landing offset | wrong target coordinates, wind sign or heading reference |
| Oscillation while tracking | `k_heading` or `k_cross` too high |
| Crash or garbage results | different `PG_N` in the library and the program, or not enough heap |
