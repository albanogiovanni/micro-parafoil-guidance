# micro-parafoil-guidance

Autonomous precision landing for parafoils, in C99 for microcontrollers.

The library plans a trajectory to the landing point, tracks it with brake commands, replans in
flight and estimates the wind from GPS velocity. Planning follows
[Leeman et al. (2023)](https://doi.org/10.1007/s12567-021-00406-z): sequential convex programming,
solving one small convex problem (SOCP) per iteration.

It uses single precision, depends only on `libm` and does not allocate memory after initialization.

## Scope

This is a library to integrate into your own flight software in C, not a complete autopilot. Your
application provides:

- navigation: position, velocity and altitude above the landing point;
- the servo outputs;
- failsafes, such as what to do when GPS or the plan is lost.

The examples use a simple simulator without sensor noise, and this repository includes no flight test
results. Test the library on your vehicle before relying on it.

## Build

```sh
make -j                       # build/libparafoil_guidance.a
make examples
./build/examples/plan         # plan one landing
./build/examples/closed_loop  # full flight against a simple simulator
```

To use it in your program:

```sh
cc -std=c99 -O2 -Iinclude main.c build/libparafoil_guidance.a -lm
```

## Documentation

- [User guide](docs/guide.md): inputs, planning, flight loop, parameters and embedded targets.
- [Formulation](docs/formulation.md): how the paper maps to the code.
- Headers in [`include/`](include): API reference.

## Reference

Leeman et al., *Autonomous parafoil precision landing using convex real-time optimized guidance and
control*, CEAS Space Journal, 2023. The authors' Python implementation is
[parafoil_SCP_guidance](https://github.com/antoineleeman/parafoil_SCP_guidance).

## Third-party code

`qoco/` contains [QOCO](https://github.com/qoco-org/qoco) v0.3.2 (BSD-3-Clause), QDLDL (Apache-2.0)
and AMD (BSD-3-Clause), with [local changes](qoco/PATCHES.md).
