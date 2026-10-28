# Del paper al código

[← README](../README.md)

## Dónde está cada ecuación

| Paper | Qué es | Dónde |
|---|---|---|
| Ec. 2 | densidad ρ(z) | `atmosphere.c`: `pg_air_density` |
| Ec. 6 | velocidades v(z), r(z) | `pg_speed_at_altitude` |
| Ec. 7 y 9 | tiempo de descenso y de vuelo t_f | `pg_time_to_altitude` |
| Ec. 8 | altura z(t) | `pg_altitude_at_time` |
| Ec. 14 | u lineal entre nodos | `trajectory.c`: `pg_trajectory_sample` |
| Ec. 16 | costo de suavidad | `socp_build.c`: `fill_cost` |
| Ec. 18 | dinámica discreta | `socp_build.c` (igualdades) y `pg_trajectory_complete` |
| Ec. 11 y 13 | tasa de giro δ y rumbo ψ | `pg_trajectory_complete` |
| Ec. 24a/24b | linealización de ‖u‖ = v | `socp_build.c`: `fill_constraints` |
| Ec. 25e | límite de tasa de giro | `fill_constraints` |
| Ec. 25a y 26a | costo de cada etapa | `fill_cost` y `guidance.c`: `scp_cost` |
| Algoritmo 1 | SCP en dos etapas | `guidance.c`: `pg_guidance_iterate` |
| Ec. 29 y 30 | controlador | `controller.c` |
| Sec. 4.2 | re-planificación | `replan.c` |
| — | estimación de viento (no está en el paper) | `wind.c` |

El SOCP completo (variables, costo y orden de las restricciones) está descrito al principio
de `src/socp_build.c`.

## Ajustes para `float`

El método de punto interior necesita esto para funcionar en precisión simple:

- **Variables sin dimensiones.** Velocidades en unidades de V = v₀, distancias en unidades
  de L = V·Δt, y el costo dividido por L. Sin esto, α₁·t pesaba ~1e4 frente a ~1e-3 del resto
  y QOCO fallaba seguido.
- **Tolerancias.** 1e-4, y 1e-2 para "inexacto" (las de fábrica, 1e-7, son para `double`).
- **Soluciones casi factibles.** Lejos del blanco QOCO a veces se estanca. Si su mejor
  iteración tiene residuo primal < 3e-2 (~0,5 m/s o ~3 m) se usa igual: por el Lema 1 del
  paper, cualquier solución factible es un paso válido de SCP.
- **Regularización.** `kkt_static_reg_P` = 1e-4 y `kkt_static_reg_A` = 1e-3. Con el valor de
  fábrica (1e-7) no se resuelve ni el primer SOCP, y con `reg_A` diez veces más chico o más
  grande falla entre el 15 % y el 53 % de los casos.
- **Sin equilibrado Ruiz.** Escala cada cono con su primera fila, que en los conos de tasa de
  giro está vacía, y da NaN.

Con estos ajustes, en un Monte Carlo de 180 casos (60 condiciones iniciales de la Tabla 2 ×
3 vientos), 179 aterrizan a menos de 1 m del blanco y 1 termina en error de QOCO.

QOCO v0.3.2 tiene algunos detalles al resolver muchas veces seguidas el mismo problema;
están explicados en [qoco/PATCHES.md](../qoco/PATCHES.md) y al principio de `src/socp_build.c`.
