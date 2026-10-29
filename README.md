# micro-parafoil-guidance

Aterrizaje autonomo de precisión para parafoils en C99 con `float`, pensada para
microcontroladores. Implementa el método de Leeman et al., *Autonomous parafoil precision
landing using convex real-time optimized guidance and control*, CEAS Space Journal, 2023
([doi:10.1007/s12567-021-00406-z](https://doi.org/10.1007/s12567-021-00406-z)).
La implementación de referencia de los autores (notebook en Python con CVXPY) está en
[antoineleeman/parafoil_SCP_guidance](https://github.com/antoineleeman/parafoil_SCP_guidance).

Planifica con programación convexa secuencial (un SOCP por iteración, resuelto con
[QOCO](https://github.com/qoco-org/qoco)), sigue el plan con un controlador de rumbo y error
lateral, re-planifica en vuelo y estima el viento a partir del GPS. Sin dependencias fuera de
`libm` y sin memoria dinámica después de `pg_guidance_init()`.

## Compilar

```sh
make            # build/libparafoil_guidance.a
make PG_N=21    # cambia el número de nodos (por defecto 31)
make clean
```

`PG_N` y `PG_MAX_ITER` cambian el tamaño de los structs: al compilar tu programa hay que pasar
los mismos `-DPG_N=...` / `-DPG_MAX_ITER=...` que usaste para la librería.

## Documentación

- [docs/guia.md](docs/guia.md): guía completa. De lat/lon a metros, entradas del estado,
  viento, parámetros, lazo de vuelo completo, ejemplo para un CanSat y el camino de las
  correcciones hasta los servos. También la RAM y el tiempo por iteración en un STM32F411.
- [docs/formulation.md](docs/formulation.md): cómo se pasó del paper al código (dónde está
  cada ecuación y qué se ajustó para que funcione en `float`).
- [banco/README.md](banco/README.md): banco de pruebas que simula vuelos completos en la PC,
  STM32F411, ESP32 y RP2350, y mide tiempos, memoria, potencia de cálculo y precisión.
- [docs/informe_pg_n.md](docs/informe_pg_n.md): cuántos nodos usar (`PG_N`) en STM32F411, ESP32 y RP2350,
  medido con el banco: velocidad, memoria, potencia de cálculo y precisión del aterrizaje.

## Código de terceros

En `qoco/`, con sus licencias: [QOCO](https://github.com/qoco-org/qoco) v0.3.2 (BSD-3-Clause),
QDLDL (Apache-2.0) y AMD de SuiteSparse (BSD-3-Clause). Los cambios están en
[qoco/PATCHES.md](qoco/PATCHES.md).
