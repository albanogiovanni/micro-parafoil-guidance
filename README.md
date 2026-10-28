# micro-parafoil-guidance

Guía de aterrizaje de precisión para parafoils en C99 con `float`, pensada para
microcontroladores. Implementa el método de Leeman et al., *Autonomous parafoil precision
landing using convex real-time optimized guidance and control*, CEAS Space Journal, 2023
([doi:10.1007/s12567-021-00406-z](https://doi.org/10.1007/s12567-021-00406-z)).
La implementación de referencia de los autores (notebook en Python con CVXPY) está en
[antoineleeman/parafoil_SCP_guidance](https://github.com/antoineleeman/parafoil_SCP_guidance).


## Compilar

```sh
make            # build/libparafoil_guidance.a
make PG_N=21    # cambia el número de nodos (por defecto 31)
```

## Uso

```c
static pg_guidance g;
pg_params p;
pg_default_params(&p);
pg_guidance_init(&g, &p);

pg_guidance_start(&g, &state, NULL, NULL);
while (pg_guidance_iterate(&g) == PG_RUNNING) {}
pg_guidance_result(&g, &trajectory);
```

Guía completa (entradas GPS, viento, parámetros y lazo de vuelo): [guia.md](guia.md).

Cómo se pasó del paper al código: [docs/formulation.md](docs/formulation.md).

## Código de terceros

En `qoco/`, con sus licencias: [QOCO](https://github.com/qoco-org/qoco) v0.3.2 (BSD-3-Clause),
QDLDL (Apache-2.0) y AMD de SuiteSparse (BSD-3-Clause). Los cambios están en
[qoco/PATCHES.md](qoco/PATCHES.md).
