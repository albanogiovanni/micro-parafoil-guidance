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

This repository includes no flight test results. Test the library on your vehicle before relying on it.

## Build

```sh
make -j    # build/libparafoil_guidance.a
```

To use it in your program:

```sh
cc -std=c99 -O2 -Iinclude main.c build/libparafoil_guidance.a -lm
```

## Documentation

- [User guide](docs/guide.md): inputs, planning, flight loop, parameters and embedded targets.
- [Formulation](docs/formulation.md): how the paper maps to the code.
- Headers in [`include/`](include): API reference.
- [Test bench](banco/README.md) (in Spanish): simulates full flights on the PC, STM32F411, ESP32 and
  RP2350, and measures run time, memory, computing power and landing accuracy.
- [`PG_N` report](docs/informe_pg_n.md) (in Spanish): how many nodes to use on each board, measured
  with the bench.

## Reference

Leeman et al., *Autonomous parafoil precision landing using convex real-time optimized guidance and
control*, CEAS Space Journal, 2023. The authors' Python implementation is
[parafoil_SCP_guidance](https://github.com/antoineleeman/parafoil_SCP_guidance).

## License

[MIT](LICENSE), except the third-party code in `qoco/`, which keeps its own licenses:

[QOCO](https://github.com/qoco-org/qoco) v0.3.2 (BSD-3-Clause), QDLDL (Apache-2.0)
and AMD (BSD-3-Clause), with [local changes](qoco/PATCHES.md).
