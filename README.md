# micro-parafoil-guidance

Autonomous precision landing for parafoils, written in C99 for microcontrollers.

Given the current state and a wind estimate, the library plans a trajectory to the landing
point, tracks it and replans in flight. It implements the method of Leeman et al. (2023):
sequential convex programming, with one second-order cone program (SOCP) per iteration.

## Features

- **Guidance:** minimizes landing error, final heading error and turning effort under a turn
  rate limit.
- **Controller:** tracks the plan with asymmetric and symmetric brake commands.
- **Replanning:** periodic or on deviation, warm-started from the current plan.
- **Wind estimation:** from GPS velocity only.
- **Embedded friendly:** single precision, depends only on `libm`, no allocation after
  initialization, and bounded work per call.

## Quick start

```sh
make -j           # build/libparafoil_guidance.a
make examples     # build/examples/
./build/examples/plan
./build/examples/closed_loop
```

Minimal use:

```c
#include <stddef.h>

#include "pg_guidance.h"

static pg_guidance g;
static pg_trajectory plan;

int main(void)
{
    pg_params p;
    pg_default_params(&p);
    if (pg_guidance_init(&g, &p) != PG_OK) {
        return 1;
    }

    pg_state s = {
        .pos = {500.0f, -300.0f}, /* north, east of the target [m] */
        .heading = 0.0f,          /* [rad] */
        .altitude = 800.0f,       /* above the target [m] */
        .airspeed = 15.0f,        /* [m/s] */
        .sink_rate = 5.0f,        /* [m/s] */
        .wind = {0.0f, 2.0f},     /* [m/s] */
    };
    pg_status st = pg_guidance_start(&g, &s, NULL, NULL);
    while (st == PG_RUNNING) {
        st = pg_guidance_iterate(&g);
    }
    if (g.iter == 0) {
        return 1; /* no solution */
    }
    pg_guidance_result(&g, &plan);
    return 0;
}
```

```sh
cc -std=c99 -O2 -Iinclude main.c build/libparafoil_guidance.a -lm
```

## Memory

| Nodes (`PG_N`) | `pg_guidance` struct | Heap |
|---|---|---|
| 31 (default) | 9.7 KB | 102 KB |
| 21 | 6.6 KB | 69 KB |

Measured in a 32-bit build. Use `make PG_N=21` on targets with 128 KB of RAM, such as the STM32F411.

## Documentation

- [User guide](docs/guide.md): build, inputs, flight loop, embedded targets, troubleshooting.
- [API reference](docs/api.md): functions, types and default parameters.
- [Formulation](docs/formulation.md): where each equation of the paper is implemented, and the
  changes needed for `float`.

## Limitations

- The wind is assumed constant below the current altitude, unless a profile is given.
- Obstacles and terrain are not modeled.
- The default controller gains are a starting point and must be tuned on the real vehicle.

## Reference

Leeman et al., *Autonomous parafoil precision landing using convex real-time optimized guidance
and control*, CEAS Space Journal, 2023.
[doi:10.1007/s12567-021-00406-z](https://doi.org/10.1007/s12567-021-00406-z)

The authors' Python implementation is at
[antoineleeman/parafoil_SCP_guidance](https://github.com/antoineleeman/parafoil_SCP_guidance).

## Third-party code

`qoco/` contains [QOCO](https://github.com/qoco-org/qoco) v0.3.2 (BSD-3-Clause), QDLDL
(Apache-2.0) and AMD from SuiteSparse (BSD-3-Clause). Local changes are listed in
[qoco/PATCHES.md](qoco/PATCHES.md).
