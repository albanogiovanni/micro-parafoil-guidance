# Guía de uso

[← README](../README.md)

Esta guía explica cómo compilar la librería, qué datos hay que darle (posición GPS, velocidad,
altura, viento, punto de aterrizaje) y cómo se arma el lazo completo en vuelo: navegación,
guía, controlador y re-planificación.

## 1. Compilar y enlazar

```sh
make                  # build/libparafoil_guidance.a
make PG_N=21          # menos nodos: menos RAM y menos tiempo por iteración
make PG_MAX_ITER=30   # tope de iteraciones SCP (tamaño del historial de costos)
make clean
```

Para usarla desde tu programa:

```sh
cc -std=c99 -O2 -Iinclude mi_programa.c build/libparafoil_guidance.a -lm
```

`PG_N` y `PG_MAX_ITER` cambian el tamaño de los structs. Si los cambiás, hay que compilar tu
programa con los mismos `-DPG_N=...` y `-DPG_MAX_ITER=...` que la librería.

**Memoria.** `pg_guidance` ocupa varios KB, así que conviene declararlo `static` y no en la
pila. La única memoria dinámica la pide QOCO dentro de `pg_guidance_init()`, una sola vez.
Para saber cuánta RAM necesita tu placa, llamá a `pg_heap_peak()` (`pg_heap.h`) después del
init (con `PG_N=31` da unos 100 KB; con `PG_N=21`, unos 69 KB). En un STM32F411, con 128 KB de
RAM, hay que usar `PG_N=21`: ver la sección 10.8.

## 2. Convenciones

Toda la librería usa las mismas convenciones (`include/pg_types.h`):

| Magnitud | Convención |
|---|---|
| Posición | plano horizontal en **metros**, con **origen en el punto de aterrizaje** |
| Ejes | `n` = Norte, `e` = Este (`pg_vec2 {n, e}`) |
| Altura | metros **sobre el punto de aterrizaje** (no sobre el nivel del mar) |
| Rumbo ψ | radianes, desde el Norte, en sentido horario: velocidad = v·(cos ψ, sin ψ) |
| Tasa de giro | rad/s, positiva = giro a la derecha |
| Descenso | m/s, **positivo hacia abajo** |
| Unidades | SI: m, s, rad, kg/m³ |

### Notación del paper ↔ código

| Paper | Código | Qué es |
|---|---|---|
| x1 | `pos.n` | posición hacia el Norte desde el blanco [m] (negativo = al Sur) |
| x2 | `pos.e` | posición hacia el Este desde el blanco [m] (negativo = al Oeste) |
| z | `altitude` | altura sobre el blanco [m] |
| ψ | `heading` | rumbo de la velocidad respecto del aire [rad] |
| v | `airspeed` | velocidad horizontal respecto del aire [m/s] |
| r | `sink_rate` | velocidad de descenso [m/s] |
| w | `wind` (o `wind_disp` por tramo) | viento [m/s] (desplazamiento por tramo [m]) |
| ψ_f | `params.final_heading` | rumbo final deseado [rad] |
| ψ̇_m | `params.turn_rate_max` | tasa de giro máxima [rad/s] |
| u_k | `plan.vel[k]` | velocidad respecto del aire en el nodo k [m/s] |
| δ_k | `plan.turn_rate[k]` | tasa de giro de referencia [rad/s] |

La posición horizontal (x1, x2) y la altura z van en **campos separados**. La guía solo
optimiza la posición horizontal. La altura no es una variable de optimización: sirve para
calcular el tiempo de vuelo que queda (Ec. 7–9) y cómo cambia la velocidad al bajar (Ec. 6).

Hay una diferencia con el paper: el paper alinea x1 con el rumbo final deseado, y la librería
lo alinea con el **Norte**. El rumbo final se da aparte, en `final_heading`.

Ejemplo: el parafoil está 500 m al norte, 300 m al oeste y 800 m arriba del blanco:

```c
pg_state s;
s.pos.n = 500.0f;     /* x1: Norte */
s.pos.e = -300.0f;    /* x2: Este (negativo = Oeste) */
s.altitude = 800.0f;  /* z */
```

## 3. Punto de aterrizaje y GPS: de lat/lon a metros

La librería **no recibe latitud y longitud**. El punto de aterrizaje no se pasa como dato:
**es el origen** del sistema de coordenadas. Así que la navegación tiene que convertir cada
posición GPS a metros Norte/Este respecto del blanco.

**Qué dice el paper.** En la Sec. 2 (pie de la Fig. 1), el problema se plantea en un sistema
inercial *"whose origin O_I lies at the desired landing point, with x1_I aligned with the
desired final heading"*. El paper no habla de lat/lon ni explica por qué elige ese sistema:
supone que la navegación ya entrega la posición en él. La librería usa x1 = Norte y pasa el
rumbo final como parámetro aparte (`final_heading`). Es lo mismo rotado, y así se usa
directamente el Norte del GPS.

**Por qué en metros** (explicación nuestra, no del paper):

- La dinámica discreta (Ec. 18), `x_(k+1) = x_k + dt/2·(u_k + u_(k+1)) + w_k`, suma
  velocidades en m/s multiplicadas por segundos. Un grado de longitud mide 111 km·cos(lat), así
  que en grados la relación deja de ser lineal y el SOCP deja de ser convexo.
- El costo `α1·‖x_N‖` es la distancia al blanco. En grados no sería una distancia euclídea.
- En `float`, a pocos cientos de metros del blanco, las diferencias de lat/lon son de ~1e-3°
  y se pierde precisión.

**Conversión.** Para las distancias de un aterrizaje (unos pocos km) alcanza con la
aproximación local plana (equirectangular). Las restas de lat/lon conviene hacerlas en
`double` aunque después se pase a `float`, porque en `float` se pierden los decimales finos.

```c
#include <math.h>
#include "pg_types.h"

#define EARTH_RADIUS 6371000.0  /* [m] */
#define DEG2RAD (3.14159265358979 / 180.0)

/* Punto de aterrizaje (el origen), en grados y metros sobre el nivel del mar. */
typedef struct {
    double lat, lon;
    float alt;
} geo_target;

/* Posición GPS (grados) -> metros Norte/Este respecto del blanco. */
static pg_vec2 geo_to_ne(const geo_target *tgt, double lat, double lon)
{
    pg_vec2 p;
    p.n = (float)((lat - tgt->lat) * DEG2RAD * EARTH_RADIUS);
    p.e = (float)((lon - tgt->lon) * DEG2RAD * EARTH_RADIUS * cos(tgt->lat * DEG2RAD));
    return p;
}

/* Altura GPS (sobre el nivel del mar) -> altura sobre el blanco. */
static float altitude_above_target(const geo_target *tgt, float alt_msl)
{
    return alt_msl - tgt->alt;
}
```

Las dos alturas tienen que medirse respecto de la misma referencia: si el GPS da altura
elipsoidal, la del blanco también tiene que ser elipsoidal (o ambas sobre el geoide).

Las velocidades del GPS ya vienen en Norte/Este (NED) y se pasan directo:
`pg_vec2 vel = {vel_north, vel_east};`. Los ángulos que vengan en grados hay que pasarlos a
radianes: `heading = heading_deg * DEG2RAD`.

## 4. Variables de entrada: `pg_state`

Cada vez que se planifica, la guía recibe el estado actual en un `pg_state`:

| Campo | Unidad | Qué es | De dónde sale |
|---|---|---|---|
| `pos` | m | posición respecto del blanco | GPS → `geo_to_ne()` |
| `heading` | rad | rumbo de la velocidad **respecto del aire** | ver 4.2 |
| `altitude` | m | altura sobre el blanco, **> 0** | GPS o barómetro (4.1) |
| `airspeed` | m/s | velocidad horizontal respecto del aire, **> 0** | ver 4.2 |
| `sink_rate` | m/s | velocidad de descenso, positiva, **> 0** | GPS o barómetro (4.1) |
| `wind` | m/s | viento (hacia dónde va el aire), `{n, e}` | `pg_wind` (4.3) |

Si `altitude`, `airspeed` o `sink_rate` no son > 0, `pg_guidance_start` devuelve
`PG_ERROR_INPUT`.

### ¿Y la presión, la temperatura, la densidad?

No son entradas. La densidad del aire la calcula un modelo fijo, ρ(z) = ch·(1 − z·cz)^ce
(Ec. 2, parámetros `rho_ch`, `rho_cz`, `rho_ce`). A partir de él, la guía calcula cómo cambian
la velocidad y el descenso al bajar (Ec. 6) y el tiempo de vuelo que queda (Ec. 9). Solo
importa el cociente ρ(z0)/ρ(z), así que `rho_ch` (la densidad al nivel del suelo) no cambia el
resultado.

El barómetro y el termómetro sirven solo de forma indirecta, para medir la altura y el
descenso (4.1).

### 4.1 Altura y velocidad de descenso

- **Solo GPS:** `altitude = alt_gps − alt_blanco`, y `sink_rate = vel_down` (en NED la
  componente vertical ya es positiva hacia abajo). La altura del GPS suele tener errores de
  varios metros, así que conviene filtrarla.
- **Con barómetro:** altura relativa al blanco a partir de la presión `p` y de la presión
  `p_blanco` medida en el punto de aterrizaje (en tierra, antes del vuelo):

  ```c
  /* Fórmula barométrica estándar (troposfera). */
  float altitude = 44330.0f * (1.0f - powf(p / p_blanco, 0.1903f));
  ```

  El descenso es la derivada de esa altura, filtrada (por ejemplo, un pasa bajos o un Kalman
  que combine barómetro y acelerómetro). El paper sugiere justamente variómetro, IMU, GPS o
  barómetro combinados con un filtro de Kalman (Sec. 2.3.1).

`sink_rate` y `airspeed` se toman **a la altura actual**: la guía extrapola cómo cambian más
abajo.

### 4.2 Rumbo y velocidad respecto del aire

La guía trabaja con la velocidad **respecto del aire** `u`, no con la del suelo. Las dos se
relacionan así:

```
velocidad_GPS (suelo) = u (aire) + viento
```

- **Solo GPS:** con el viento estimado (4.3), `u = vel_gps − wind`. Entonces
  `heading = atan2f(u.e, u.n)` y `airspeed = hypotf(u.n, u.e)`. El estimador de viento también
  entrega `airspeed` directamente (`pg_wind_estimator.airspeed`), que es más estable.
- **Con IMU/magnetómetro:** `heading` puede venir del rumbo de la IMU. Ojo: tiene que ser el
  rumbo de la velocidad respecto del aire. Si el parafoil derrapa o el magnetómetro tiene
  declinación sin corregir, hay diferencias. El Norte de la librería es el Norte geográfico (el
  del GPS), así que hay que sumar la declinación magnética.
- **Sin viento estimado todavía:** al principio se puede usar el rumbo y la velocidad del GPS
  (`wind = {0, 0}`) y re-planificar cuando ya haya un estimado.

### 4.3 Viento

`pg_wind` estima el viento solo con la velocidad del GPS. Al girar, los vectores de velocidad
respecto del suelo dibujan un círculo de centro = viento y radio = airspeed, y el estimador
ajusta ese círculo.

```c
#include "pg_wind.h"

pg_wind_estimator we;
pg_wind_init(&we, 0.98f, 2.0f); /* olvido por muestra, dispersión mínima [m/s] */

/* En cada muestra del GPS: */
pg_vec2 vg = {gps.vel_north, gps.vel_east};
pg_wind_update(&we, vg);
if (we.valid) {
    /* we.wind  [m/s] y we.airspeed [m/s] */
}
```

- `forget`: 0.98 a 5 Hz da una memoria de unos 10 s. Con un GPS más rápido, usar un valor más
  cercano a 1 (por ejemplo 0.996 a 25 Hz).
- `min_spread`: el ajuste solo se acepta si las muestras recorren rumbos variados. **Hace falta
  girar**: en vuelo recto el círculo no queda determinado y se conserva el último estimado
  (`we.valid` sigue en `false` hasta el primer giro). Una espiral o un giro de 360° al empezar
  la fase guiada sirve.
- La guía supone el mismo viento en todas las alturas que faltan. Si tenés un perfil de viento
  (pronóstico, sondeo), podés pasarlo por tramo con `wind_disp` (ver 6).

## 5. Parámetros

### `pg_params` (guía)

`pg_default_params()` los llena con los valores del paper (Tabla 2). Se pasan a
`pg_guidance_init()`, que los copia en `g.params`.

| Campo | Defecto | Qué es |
|---|---|---|
| `final_heading` | π/2 (Este) | rumbo final deseado ψ_f [rad]. **Hay que fijarlo**, normalmente contra el viento |
| `turn_rate_max` | 0.14 rad/s | tasa de giro máxima del vehículo |
| `alpha1` | 100 | peso de la distancia final al blanco |
| `alpha2` | 10 | peso del rumbo final |
| `alpha3` | 1 | peso de la holgura ε en la etapa 2 |
| `eps_h` | 0.1 m/s | ε fijo de la etapa 1 |
| `eps_cost` | 0.01 | convergencia: cambio de costo menor a esto |
| `max_iter` | 50 | iteraciones SCP como máximo (≤ `PG_MAX_ITER`) |
| `rho_ch`, `rho_cz`, `rho_ce` | 1.225, 2.256e-5, 4.2559 | modelo de densidad (Ec. 2) |

> **Importante para vehículos lentos (airspeed < 10 m/s): subir `alpha3`.** El término de
> rumbo final, `alpha2·(1 − d'u_N / v_N)`, baja si la velocidad final crece en la dirección
> deseada, y en la etapa 2 la holgura ε permite que crezca hasta v + ε. Cada m/s de ε ahorra
> `alpha2/v_N` en el rumbo y cuesta `alpha3`. Si `alpha2/v_N > alpha3`, a la guía le conviene
> inflar ε, y el plan resultante es imposible de volar: velocidades de varias veces la real.
> Con los valores del paper (`alpha2` = 10, `alpha3` = 1) eso pasa con menos de 10 m/s, que
> es el caso de un CanSat. Regla: **`alpha3` > `alpha2` / v_final**, con margen. Por ejemplo,
> `alpha3 = 10` para 5–10 m/s. El vehículo del paper vuela a 15 m/s y no tiene este problema.

**Aterrizar contra el viento.** El viento apunta hacia donde va el aire, así que el rumbo
contra el viento es el opuesto:

```c
g.params.final_heading = atan2f(-wind.e, -wind.n);
```

Se puede cambiar `g.params.final_heading` en cualquier momento antes de
`pg_guidance_start()` (o de `pg_replan()`): el rumbo final se lee al empezar cada plan.

### `pg_controller_params` (controlador)

`pg_controller_default_params()`. **Son un punto de partida: hay que ajustarlos con el
vehículo real.**

| Campo | Defecto | Qué es |
|---|---|---|
| `k_heading` | 0.5 1/s | giro extra por cada rad de error de rumbo |
| `k_cross` | 0.002 rad/(s·m) | giro extra por cada m de error lateral |
| `k_along` | 0.01 1/m | freno simétrico por cada m de adelanto |
| `sym_brake_max` | 0.5 | freno simétrico máximo [0..1] |
| `turn_rate_max` | 0.14 rad/s | saturación (igual a la de `pg_params`) |

### `pg_replan_params` (re-planificación)

`pg_replan_default_params()`:

| Campo | Defecto | Qué es |
|---|---|---|
| `period` | 10 s | re-planificar como máximo cada este tiempo |
| `max_deviation` | 30 m | o antes, si el desvío respecto de la referencia supera esto |
| `min_time_to_go` | 15 s | con menos tiempo restante ya no se re-planifica |
| `max_iter` | 15 | iteraciones SCP por re-planificación |

## 6. Planificar una vez

```c
#include "pg_guidance.h"
#include "pg_trajectory.h"

static pg_guidance g;      /* varios KB: estático */
static pg_trajectory plan;

pg_params p;
pg_default_params(&p);
p.final_heading = atan2f(-wind.e, -wind.n); /* contra el viento */
if (pg_guidance_init(&g, &p) != PG_OK) { /* parámetros inválidos o sin memoria */ }

pg_state s = {
    .pos = geo_to_ne(&target, gps.lat, gps.lon),
    .heading = heading,
    .altitude = altitude,
    .airspeed = airspeed,
    .sink_rate = sink_rate,
    .wind = wind,
};

pg_status st = pg_guidance_start(&g, &s, NULL, NULL);
while (st == PG_RUNNING) {
    st = pg_guidance_iterate(&g);
    /* Cada iteración ya deja una trayectoria usable (Lema 1 del paper):
     * si se acaba el tiempo disponible, se puede cortar acá. */
}
pg_guidance_result(&g, &plan);
plan.t0 = t_now; /* pg_guidance_result deja t0 = 0: pasarlo al reloj propio */
```

Argumentos opcionales de `pg_guidance_start(&g, &s, wind_disp, initial_vel)`:

- `wind_disp`: `NULL` usa `s.wind` constante. Si no, un array de `PG_N − 1` desplazamientos
  por viento **en metros**, uno por tramo (viento del tramo × `dt`). `dt` es el tiempo de vuelo
  restante dividido por `PG_N − 1`, y se puede calcular antes con
  `pg_time_to_altitude(&p, sink_rate, altitude, 0) / (PG_N - 1)` (`pg_atmosphere.h`).
- `initial_vel`: `NULL` arranca linealizando con vuelo recto en el rumbo actual. Si no,
  `PG_N` velocidades respecto del aire (por ejemplo, las del plan anterior). `pg_replan()` ya
  lo hace solo.

### Estados (`pg_status`)

| Estado | Significado | Qué hacer |
|---|---|---|
| `PG_RUNNING` | todavía no convergió | llamar otra vez a `pg_guidance_iterate` |
| `PG_CONVERGED` | convergieron las dos etapas | usar `pg_guidance_result` |
| `PG_MAX_ITER_REACHED` | se llegó a `max_iter` | la última solución es usable |
| `PG_ERROR_SOLVER` | QOCO falló en esta iteración | `pg_guidance_result` da la última válida (si hubo alguna: `g.iter > 0`) |
| `PG_ERROR_INPUT` | parámetros o estado inválidos | revisar `altitude`, `airspeed`, `sink_rate` > 0 y los parámetros |
| `PG_ERROR_SETUP` | QOCO no se pudo inicializar | falta memoria, o no se llamó a `pg_guidance_init` |

## 7. Salida: la trayectoria

`pg_trajectory` tiene `PG_N` nodos separados `dt` segundos, desde `t0` hasta el aterrizaje
previsto (`pg_trajectory_end_time(&plan)`):

| Campo | Qué es |
|---|---|
| `pos[k]` | posición x_k [m]; `pos[PG_N-1]` es el punto de aterrizaje previsto (≈ 0,0) |
| `vel[k]` | velocidad respecto del aire u_k [m/s] |
| `airspeed[k]` | v_k [m/s] |
| `heading[k]` | rumbo ψ_k [rad] |
| `turn_rate[k]` | tasa de giro δ_k [rad/s], constante entre nodos |
| `wind_disp[k]` | desplazamiento por viento del tramo [m] |
| `eps` | holgura ε de la solución [m/s] |

Para leerla en cualquier instante (en el mismo reloj que `t0`):

```c
pg_reference ref;
pg_trajectory_sample(&plan, t_now, &ref);
/* ref.pos, ref.vel_air, ref.vel_ground, ref.heading, ref.turn_rate */
```

## 8. Lazo de vuelo completo

Este ejemplo es genérico y usa los parámetros por defecto del paper, pensados para
vehículos de 10 m/s o más. **Para un CanSat u otro vehículo lento, usar el de la sección 9.6.**

Esquema típico, con frecuencias orientativas:

| Tarea | Frecuencia | Funciones |
|---|---|---|
| Navegación (GPS, barómetro) | 5–10 Hz | `geo_to_ne`, filtros propios |
| Estimación de viento | cada muestra del GPS | `pg_wind_update` |
| Controlador | 5–20 Hz | `pg_controller_update` |
| Re-planificación | cuando haga falta | `pg_replan_needed`, `pg_replan` |

Las funciones `read_sensors()`, `set_brakes()` y `time_s()` son de tu plataforma. Todos los
tiempos (`t0` de la trayectoria, `t` del controlador y de la re-planificación) tienen que usar
el mismo reloj.

```c
#include <math.h>

#include "pg_controller.h"
#include "pg_guidance.h"
#include "pg_replan.h"
#include "pg_trajectory.h"
#include "pg_wind.h"

typedef struct {
    double lat, lon;          /* GPS [grados] */
    float alt_msl;            /* GPS o barómetro [m] */
    float vel_n, vel_e;       /* velocidad GPS respecto del suelo [m/s] */
    float vel_down;           /* positiva hacia abajo [m/s] */
} sensors;

/* De tu plataforma */
float time_s(void);
bool read_sensors(sensors *out);           /* true si hay una muestra nueva */
void set_brakes(float asym, float sym);    /* asym [-1..1], sym [0..1] */

static pg_guidance g;
static pg_trajectory plan;

/* Arma el pg_state con la navegación y el viento estimado. */
static pg_state make_state(const geo_target *tgt, const sensors *m, const pg_wind_estimator *we)
{
    pg_state s;
    s.pos = geo_to_ne(tgt, m->lat, m->lon);
    s.altitude = altitude_above_target(tgt, m->alt_msl);
    s.sink_rate = m->vel_down;
    s.wind = we->valid ? we->wind : (pg_vec2){0.0f, 0.0f};
    pg_vec2 u = {m->vel_n - s.wind.n, m->vel_e - s.wind.e}; /* respecto del aire */
    s.heading = atan2f(u.e, u.n);
    s.airspeed = we->valid ? we->airspeed : hypotf(u.n, u.e);
    return s;
}

void guided_flight(const geo_target *tgt)
{
    pg_params p;
    pg_default_params(&p);
    pg_controller_params cp;
    pg_controller_default_params(&cp);
    pg_replan_params rp;
    pg_replan_default_params(&rp);
    pg_wind_estimator we;
    pg_wind_init(&we, 0.98f, 2.0f);

    if (pg_guidance_init(&g, &p) != PG_OK) {
        return;
    }

    /* 1) Fase de estimación: girar hasta tener viento. */
    sensors m;
    while (!we.valid) {
        if (read_sensors(&m)) {
            pg_wind_update(&we, (pg_vec2){m.vel_n, m.vel_e});
        }
        set_brakes(0.5f, 0.0f); /* giro suave a la derecha */
    }

    /* 2) Primer plan, aterrizando contra el viento. */
    g.params.final_heading = atan2f(-we.wind.e, -we.wind.n);
    pg_state s = make_state(tgt, &m, &we);
    float t = time_s();
    pg_status st = pg_guidance_start(&g, &s, NULL, NULL);
    while (st == PG_RUNNING) {
        st = pg_guidance_iterate(&g);
    }
    if (g.iter == 0) {
        return; /* ninguna solución: seguir con un modo de respaldo */
    }
    pg_guidance_result(&g, &plan);
    plan.t0 = t;

    /* 3) Seguimiento y re-planificación hasta tocar tierra. */
    while (s.altitude > 0.5f) {
        if (!read_sensors(&m)) {
            continue;
        }
        t = time_s();
        pg_wind_update(&we, (pg_vec2){m.vel_n, m.vel_e});
        s = make_state(tgt, &m, &we);

        if (pg_replan_needed(&rp, &plan, t, s.pos)) {
            pg_trajectory next;
            st = pg_replan(&g, &rp, &s, &plan, t, &next);
            if (st == PG_CONVERGED || st == PG_MAX_ITER_REACHED) {
                plan = next; /* si falla, se sigue el plan anterior */
            }
        }

        pg_controller_output out;
        pg_controller_update(&cp, &plan, t, s.pos, s.heading, &out);
        set_brakes(out.brake_asym, out.brake_sym);
    }
}
```

Notas:

- `pg_replan()` bloquea mientras itera (hasta `rp.max_iter` SOCPs). Si el controlador no
  puede esperar, ejecutá la re-planificación en otra tarea o en partes: llamá a
  `pg_guidance_iterate()` una vez por ciclo y cambiá de plan al terminar.
- `pg_controller_output` también trae `turn_rate_cmd` [rad/s], por si tu vehículo tiene un lazo
  interno de tasa de giro en vez de mandar los frenos directo, y los errores `cross_track` y
  `along_track` [m] para telemetría.
- `brake_asym` positivo = giro a la derecha. Cómo se traduce a cada línea de freno depende del
  vehículo.

## 9. Ejemplo práctico: CanSat

Un caso completo con números **inventados pero plausibles**. Los valores del vehículo
(airspeed, tasa de giro) hay que medirlos en vuelos de prueba.

### 9.1 Escenario

| Dato | Valor del ejemplo | Comentario |
|---|---|---|
| Masa | 500 g | |
| Altura al liberar | 500 m sobre el blanco | |
| Posición al liberar | 40 m al Norte, 60 m al Este del blanco | |
| Velocidad de descenso | 5 m/s | a 500 m; la guía la extrapola al bajar |
| Airspeed | 8 m/s | supuesto: planeo ≈ 1.6 |
| Tasa de giro máxima | 0.3 rad/s | un canopy chico gira más rápido que el del paper (0.14) |
| Viento | 4 m/s hacia el Este (`{0, 4}`) | sopla del Oeste |
| GPS | 1 Hz | |
| Tiempo de vuelo | ≈ 100 s | |

Con 500 m de altura y solo 72 m de distancia **sobra mucha altura**: en 100 s a 8 m/s recorre
unos 800 m respecto del aire. La guía la gasta con un circuito largo. Es lo esperado.

### 9.2 Cargar el estado y planificar

```c
#include <math.h>
#include <stdio.h>

#include "pg_guidance.h"
#include "pg_trajectory.h"

#define RAD2DEG 57.2957795f

static pg_guidance g;
static pg_trajectory plan;

int main(void)
{
    /* Parámetros: los del paper, ajustados al CanSat */
    pg_params p;
    pg_default_params(&p);
    p.turn_rate_max = 0.3f; /* canopy chico */
    p.alpha3 = 10.0f;       /* airspeed < 10 m/s: ver la nota de la sección 5 */
    pg_vec2 wind = {0.0f, 4.0f};                /* 4 m/s hacia el Este */
    p.final_heading = atan2f(-wind.e, -wind.n); /* contra el viento: Oeste, -90° */
    if (pg_guidance_init(&g, &p) != PG_OK) {
        return 1;
    }

    /* Estado al liberar */
    pg_state s;
    s.pos.n = 40.0f;      /* 40 m al Norte del blanco */
    s.pos.e = 60.0f;      /* 60 m al Este del blanco */
    s.altitude = 500.0f;  /* 500 m sobre el blanco */
    s.heading = 0.0f;     /* volando hacia el Norte (respecto del aire) */
    s.airspeed = 8.0f;    /* m/s respecto del aire */
    s.sink_rate = 5.0f;   /* m/s, positivo hacia abajo */
    s.wind = wind;

    pg_status st = pg_guidance_start(&g, &s, NULL, NULL);
    while (st == PG_RUNNING) {
        st = pg_guidance_iterate(&g);
    }
    if (g.iter == 0) {
        return 1; /* ninguna solución */
    }
    pg_guidance_result(&g, &plan);

    pg_vec2 land = plan.pos[PG_N - 1];
    printf("tiempo de vuelo: %.1f s (dt = %.2f s)\n", pg_trajectory_end_time(&plan), plan.dt);
    printf("aterrizaje previsto: n = %.2f m, e = %.2f m\n", land.n, land.e);
    printf("rumbo final: %.0f grados\n", plan.heading[PG_N - 1] * RAD2DEG);
    printf("eps: %.3f m/s\n", plan.eps);
    return 0;
}
```

Salida (PC, `PG_N` = 31; converge en 19 iteraciones SCP):

```
tiempo de vuelo: 101.2 s (dt = 3.37 s)
aterrizaje previsto: n = -0.00 m, e = 0.00 m
rumbo final: -91 grados
eps: 0.000 m/s
```

La trayectoria (cada 5 nodos) sube hacia el Norte, gira a la izquierda y vuelve al blanco
contra el viento:

```
  t =   0.0 s  n =   40.0  e =   60.0  rumbo =    0°
  t =  16.9 s  n =  174.3  e =  122.4  rumbo =  -12°
  t =  33.7 s  n =  281.6  e =  117.4  rumbo =  -61°
  t =  50.6 s  n =  277.3  e =   57.9  rumbo = -121°
  t =  67.5 s  n =  176.7  e =   41.2  rumbo = -153°
  t =  84.3 s  n =   61.4  e =   43.9  rumbo = -142°
  t = 101.2 s  n =   -0.0  e =    0.0  rumbo =  -91°
```

**Verificar `plan.eps`.** Es la holgura de velocidad del plan. Si queda en ~0 (hasta unas
décimas de m/s), el plan es volable. Si es de varios m/s, el plan "llega" usando velocidades
que el CanSat no tiene: el blanco **no es alcanzable** (ver 9.5), o falta subir `alpha3`.
Con `alpha3 = 1` este mismo ejemplo da ε = 91 m/s.

Si la posición viene del GPS, la única diferencia es cómo se llena `s.pos` (sección 3):

```c
geo_target blanco = {-31.43520, -64.19340, 432.0f}; /* coordenadas de ejemplo */
s.pos = geo_to_ne(&blanco, gps_lat, gps_lon);
s.altitude = altitude_above_target(&blanco, gps_alt);
```

### 9.3 Parámetros sugeridos para el CanSat

```c
pg_controller_params cp;
pg_controller_default_params(&cp);
cp.turn_rate_max = 0.3f;     /* igual que p.turn_rate_max */

pg_replan_params rp;
pg_replan_default_params(&rp);
rp.period = 10.0f;           /* re-planificar cada 10 s (10 fixes del GPS) */
rp.max_deviation = 15.0f;    /* o antes, si se desvía más de 15 m */
rp.min_time_to_go = 10.0f;   /* los últimos ~50 m de altura: seguir el último plan */
rp.max_iter = 10;

pg_wind_estimator we;
pg_wind_init(&we, 0.95f, 1.5f); /* a 1 Hz: memoria de ~20 s */
```

- **GPS a 1 Hz.** Un giro de 360° a 0.3 rad/s dura ~21 s: con `forget` = 0.95 (memoria de
  ~20 s) el estimador alcanza a ver el círculo entero. `min_spread` = 1.5 m/s es más chico que
  el de un vehículo rápido porque el círculo tiene radio = airspeed = 8 m/s.
- **Controlador.** Puede correr a 1 Hz, con cada fix. Si corre más rápido, la posición entre
  fixes se extrapola con la última velocidad (`pos + vel·(t − t_fix)`), y el rumbo conviene
  sacarlo de la IMU (giróscopo integrado y corregido con el GPS). En nuestras simulaciones las
  dos variantes aterrizaron igual de bien.
- **Tiempo de cálculo.** A 5 m/s de descenso, cada segundo de cálculo son 5 m de altura. Hay
  que medir cuánto tarda una iteración en la placa. Si es lento, `make PG_N=21` o bajar
  `rp.max_iter`. Recordá que cada iteración ya deja un plan usable.

### 9.4 Secuencia de vuelo recomendada

1. **Antes del lanzamiento:** fijar el blanco (9.5), medir la presión de referencia y, si hay
   anemómetro en la estación, cargar ese viento como estimado inicial.
2. **Al liberar, un giro de 360° a la tasa máxima** (~21 s, ~110 m de altura), solo para
   estimar el viento con `pg_wind_update`. Es lo más importante del ejemplo, ver abajo.
3. **Primer plan** con el viento estimado y `final_heading` contra ese viento.
4. **Seguimiento** con `pg_controller_update` y **re-planificación** con
   `pg_replan_needed`/`pg_replan`. En cada re-plan, actualizar
   `g.params.final_heading` con el último viento.

El código de esta secuencia está en la sección 9.6.

**Por qué el giro inicial.** Con airspeed de 8 m/s, un viento de 4 m/s es la mitad de la
velocidad del CanSat. Si el primer plan subestima el viento, el CanSat deriva demasiado
lejos a sotavento, y cuando el estimador corrige ya no tiene velocidad para volver. En
simulaciones (modelo cinemático, ruido de GPS de ±0.3 m/s, 12 corridas por caso):

| Estrategia | Distancia final al blanco |
|---|---|
| Viento inicial 0, se estima durante el vuelo | 53 – 116 m |
| Viento inicial 25–33 % bajo, se estima durante el vuelo | 1 – 17 m en un caso, 105 – 125 m en otro |
| Giro de 360° al liberar y planificar con ese viento | 0 – 3.2 m (en los 5 casos probados) |

El simulador es simple: velocidad y descenso constantes, sin dinámica del giro ni ráfagas.
Sirve para comparar estrategias, no para predecir la precisión real.

### 9.5 Elegir el punto de aterrizaje cerca del puesto de control

Sugerencias para definir el blanco (el origen de las coordenadas):

**1. Medir el puesto de control con el propio GPS.** Antes del lanzamiento, dejar el CanSat (o
un GPS igual) en la estación terrena 2–5 minutos y promediar los fixes. Promediando se reduce
el error de un fix suelto (varios metros). Ese promedio es el `geo_target` de la estación.
Usar el mismo modelo de GPS evita diferencias de referencia de altura (elipsoide vs geoide).

**2. No apuntar a la estación misma, sino a un punto al costado.** Así la aproximación final
(contra el viento) no pasa por encima de la gente ni de la antena. Por ejemplo, 40 m hacia un
lado, en dirección perpendicular al viento. El blanco se maneja como un desplazamiento respecto
de la estación:

```c
/* Blanco a 'dist' metros de la estación, perpendicular al viento: a la izquierda mirando
 * hacia donde sopla (viento hacia el Este -> blanco al Norte de la estación). */
static pg_vec2 target_offset(pg_vec2 wind, float dist)
{
    float w = hypotf(wind.n, wind.e);
    pg_vec2 off = {dist, 0.0f}; /* sin viento: al Norte */
    if (w > 0.5f) {
        off.n = wind.e / w * dist;
        off.e = -wind.n / w * dist;
    }
    return off;
}

/* En cada fix: posición respecto de la estación, y después respecto del blanco. */
pg_vec2 p_est = geo_to_ne(&estacion, gps_lat, gps_lon);
s.pos.n = p_est.n - offset.n;
s.pos.e = p_est.e - offset.e;
```

El viento no cambia al mover el origen: solo cambia la posición.

**3. Altura con el barómetro referida a la estación.** Medir la presión en la estación (a la
altura del blanco) justo antes del lanzamiento y usarla como `p_blanco` (sección 4.1). Mejor
aún: si la estación tiene barómetro, que mande su presión por telemetría cada pocos segundos.
Así se compensa el cambio de presión del clima durante la espera en la rampa, que puede ser de
varios metros.

**4. Poder cambiar el blanco por telemetría.** Si la estación manda un blanco nuevo (o un
offset nuevo), basta con usarlo en el próximo `pg_state`: el siguiente re-plan ya apunta
ahí. Conviene forzar la re-planificación en ese momento en vez de esperar a
`pg_replan_needed`.

**5. Comprobar que el blanco sea alcanzable.** Con viento fuerte, un blanco a barlovento
puede quedar fuera de alcance. En el tiempo que queda (`tf`), el viento lleva al CanSat
`wind·tf` y él puede volar como mucho `airspeed·tf` respecto del aire. La zona alcanzable es,
aproximadamente, un círculo:

```c
#include "pg_atmosphere.h"

/* Devuelve el blanco si es alcanzable; si no, el punto alcanzable más cercano a él.
 * s->pos y target en el mismo sistema (por ejemplo, respecto de la estación).
 * margin < 1 deja lugar para los giros y el rumbo final (0.8 es razonable). */
static pg_vec2 reachable_target(const pg_params *p, const pg_state *s, pg_vec2 target, float margin)
{
    float tf = pg_time_to_altitude(p, s->sink_rate, s->altitude, 0.0f);
    pg_vec2 c = {s->pos.n + s->wind.n * tf, s->pos.e + s->wind.e * tf}; /* adonde lo lleva el viento */
    float r = margin * s->airspeed * tf;                                 /* lo que puede volar */
    float dn = target.n - c.n, de = target.e - c.e;
    float d = hypotf(dn, de);
    if (d <= r) {
        return target;
    }
    pg_vec2 t = {c.n + dn * r / d, c.e + de * r / d};
    return t;
}
```

Ejemplo: el CanSat está 300 m a sotavento del blanco, a 150 m de altura, con viento de 6 m/s.
Le quedan 30 s: el viento lo lleva 180 m más lejos y él vuela como mucho 0.8 · 8 · 30 = 192 m.
El punto más cercano que alcanza queda a 288 m del blanco. Planificando hacia el blanco
original, la guía devuelve ε = 10.5 m/s (imposible de volar). Planificando hacia el punto
alcanzable, ε = 0. Avisar a la estación del cambio sirve para ir a buscarlo.

**6. Respaldo.** Si la estación no pudo medirse, usar como blanco la posición del CanSat en
la rampa antes del lanzamiento (promediada). La rampa suele estar cerca del puesto de control.

### 9.6 Lazo de vuelo completo del CanSat

Junta todo lo anterior: giro inicial para estimar el viento, blanco al costado de la estación
comprobado con `reachable_target`, primer plan, y seguimiento con re-planificación. Usa
`geo_to_ne` y `altitude_above_target` (sección 3), y `target_offset` y `reachable_target`
(9.5).

Las funciones de plataforma (`time_s`, `read_gps`, `set_brakes`, `wait_ms`,
`send_telemetry`) son tuyas. `read_gps` no bloquea: devuelve `true` solo cuando llegó un fix
nuevo (1 vez por segundo).

```c
#include <math.h>
#include <stdbool.h>

#include "pg_atmosphere.h"
#include "pg_controller.h"
#include "pg_guidance.h"
#include "pg_replan.h"
#include "pg_trajectory.h"
#include "pg_wind.h"

typedef struct {
    double lat, lon;    /* [grados] */
    float alt_msl;      /* GPS o barómetro [m] */
    float vel_n, vel_e; /* velocidad respecto del suelo [m/s] */
    float vel_down;     /* positiva hacia abajo [m/s] */
} gps_fix;

/* De tu plataforma */
float time_s(void);
bool read_gps(gps_fix *out);            /* true si hay un fix nuevo */
void set_brakes(float asym, float sym); /* asym [-1..1], sym [0..1] */
void wait_ms(int ms);
void send_telemetry(const char *msg);

#define CANSAT_TURN_RATE 0.3f /* [rad/s] medir en vuelos de prueba */
#define TARGET_OFFSET 40.0f   /* [m] blanco al costado de la estación */
#define MAX_EPS 1.0f          /* [m/s] un plan con más holgura no es volable */
#define WIND_FIXES 22         /* fixes del giro inicial: 360° a 0.3 rad/s */

static pg_guidance g;
static pg_trajectory plan;

/* Estado respecto del blanco = estación + offset. */
static pg_state cansat_state(const geo_target *est, pg_vec2 offset, const gps_fix *f,
                             pg_vec2 wind, const pg_wind_estimator *we)
{
    pg_state s;
    pg_vec2 p = geo_to_ne(est, f->lat, f->lon);
    s.pos.n = p.n - offset.n;
    s.pos.e = p.e - offset.e;
    s.altitude = altitude_above_target(est, f->alt_msl);
    s.sink_rate = fmaxf(f->vel_down, 0.5f); /* tiene que ser > 0; mejor si viene filtrado */
    s.wind = wind;
    pg_vec2 u = {f->vel_n - wind.n, f->vel_e - wind.e}; /* respecto del aire */
    s.heading = atan2f(u.e, u.n);
    s.airspeed = we->valid ? we->airspeed : hypotf(u.n, u.e);
    return s;
}

void cansat_flight(const geo_target *estacion)
{
    pg_params p;
    pg_default_params(&p);
    p.turn_rate_max = CANSAT_TURN_RATE;
    p.alpha3 = 10.0f; /* airspeed < 10 m/s: ver la nota de la sección 5 */

    pg_controller_params cp;
    pg_controller_default_params(&cp);
    cp.turn_rate_max = CANSAT_TURN_RATE;

    pg_replan_params rp;
    pg_replan_default_params(&rp);
    rp.period = 10.0f;
    rp.max_deviation = 15.0f;
    rp.min_time_to_go = 10.0f;
    rp.max_iter = 10;

    pg_wind_estimator we;
    pg_wind_init(&we, 0.95f, 1.5f);

    if (pg_guidance_init(&g, &p) != PG_OK) {
        send_telemetry("guia: init fallo");
        return;
    }

    /* Fase 1: giro a tasa máxima para estimar el viento (~22 s, ~110 m de altura). */
    gps_fix f;
    int fixes = 0;
    set_brakes(1.0f, 0.0f);
    while (fixes < WIND_FIXES || !we.valid) {
        if (read_gps(&f)) {
            pg_wind_update(&we, (pg_vec2){f.vel_n, f.vel_e});
            fixes++;
            if (altitude_above_target(estacion, f.alt_msl) < 250.0f) {
                break; /* no gastar más altura: seguir con lo que haya */
            }
        }
        wait_ms(50);
    }
    pg_vec2 wind = we.valid ? we.wind : (pg_vec2){0.0f, 0.0f};

    /* Fase 2: elegir el blanco y hacer el primer plan. */
    pg_vec2 offset = target_offset(wind, TARGET_OFFSET);
    pg_state s = cansat_state(estacion, (pg_vec2){0.0f, 0.0f}, &f, wind, &we);
    pg_vec2 reachable = reachable_target(&p, &s, offset, 0.8f); /* todo respecto de la estación */
    if (hypotf(reachable.n - offset.n, reachable.e - offset.e) > 1.0f) {
        send_telemetry("guia: blanco fuera de alcance, se usa el punto mas cercano");
    }
    offset = reachable;
    s.pos.n -= offset.n; /* desde acá, respecto del blanco */
    s.pos.e -= offset.e;

    if (hypotf(wind.n, wind.e) > 1.0f) {
        g.params.final_heading = atan2f(-wind.e, -wind.n); /* contra el viento */
    } /* con viento casi nulo la dirección es ruido: queda el valor por defecto */
    float t_fix = time_s();
    pg_status st = pg_guidance_start(&g, &s, NULL, NULL);
    while (st == PG_RUNNING) {
        st = pg_guidance_iterate(&g);
    }
    if (g.iter == 0) {
        send_telemetry("guia: sin plan");
        set_brakes(0.0f, 0.0f);
        return;
    }
    pg_guidance_result(&g, &plan);
    plan.t0 = t_fix;
    if (plan.eps > MAX_EPS) {
        send_telemetry("guia: plan con eps alto (no volable)");
    }

    /* Fase 3: seguimiento (controlador a 20 Hz) y re-planificación (con cada fix). */
    while (s.altitude > 1.0f) {
        if (read_gps(&f)) {
            t_fix = time_s();
            pg_wind_update(&we, (pg_vec2){f.vel_n, f.vel_e});
            if (we.valid) {
                wind = we.wind;
            }
            s = cansat_state(estacion, offset, &f, wind, &we);

            if (pg_replan_needed(&rp, &plan, t_fix, s.pos)) {
                if (hypotf(wind.n, wind.e) > 1.0f) {
                    g.params.final_heading = atan2f(-wind.e, -wind.n);
                }
                pg_trajectory next;
                st = pg_replan(&g, &rp, &s, &plan, t_fix, &next);
                if ((st == PG_CONVERGED || st == PG_MAX_ITER_REACHED) && next.eps < MAX_EPS) {
                    plan = next; /* si no, se sigue el plan anterior */
                }
            }
        }

        /* Entre fixes, la posición se extrapola con la última velocidad del GPS. Con IMU,
         * conviene usar también su rumbo en vez de s.heading. */
        float t = time_s();
        pg_vec2 pos = {s.pos.n + f.vel_n * (t - t_fix), s.pos.e + f.vel_e * (t - t_fix)};
        pg_controller_output out;
        pg_controller_update(&cp, &plan, t, pos, s.heading, &out);
        set_brakes(out.brake_asym, out.brake_sym);
        wait_ms(50);
    }
    set_brakes(0.0f, 0.0f);
}
```

**Resultados en simulación.** Este código, tal cual, se probó con el simulador cinemático
(GPS a 1 Hz, ruido de ±1 m en posición y ±0.3 m/s en velocidad, airspeed 8 m/s, descenso
5 m/s, 500 m de altura, 12 corridas por caso). Distancia al blanco:

| Caso | Media | Máximo |
|---|---|---|
| 40 m N, 60 m E, viento 4 m/s al Este | 2.5 m | 5.0 m |
| 200 m N, 150 m O, viento 4.7 m/s | 3.0 m | 6.2 m |
| 300 m S, 250 m O, viento 4 m/s | 2.9 m | 5.3 m |
| Sobre la estación, sin viento | 4.8 m | 11.7 m |

Sin viento el rumbo final queda en el valor por defecto (Este), porque la dirección del
viento estimado es solo ruido. Si no hay viento, conviene fijar `p.final_heading` a mano según
el terreno. Recordá que el simulador no modela ráfagas, la dinámica del giro ni cambios de
viento con la altura.

`pg_replan` bloquea mientras itera. Mientras tanto, los frenos quedan con el último comando.
Hay que medir cuánto tarda en la placa. Si tarda más de lo aceptable, bajar `rp.max_iter` o
compilar con `PG_N=21`.

## 10. De las correcciones a los servos

Camino completo, desde el error de posición hasta el pulso de cada servo:

```
posición y rumbo medidos ─┐
                          ├─> pg_controller_update ─> brake_asym [-1..1], brake_sym [0..1]
trayectoria (plan) ───────┘                                    │
                                                         mezcla (10.2)
                                                               │
                                              freno izquierdo, freno derecho [0..1]
                                                               │
                                                  calibración por servo (10.3)
                                                               │
                                              pulso PWM [µs] ─> servo MG90S ─> línea de freno
```

La librería llega hasta `brake_asym`/`brake_sym`. La mezcla, la calibración y el PWM son
código de tu placa, y esta sección da una implementación para **STM32F411 + 2 × MG90S**.

### 10.1 Cómo se calculan las correcciones

`pg_controller_update()` (`src/controller.c`, Ec. 29 y 30 del paper) busca en la trayectoria
el punto de referencia para el instante actual y calcula los errores en los ejes de esa
trayectoria:

- `cross_track`: error lateral [m], positivo si el CanSat está **a la derecha** de la
  referencia.
- `along_track`: error longitudinal [m], positivo si va **adelantado**.
- error de rumbo = rumbo de referencia − rumbo medido [rad].

Con esos errores arma los dos comandos:

```
turn_rate_cmd = δ*(t)                       ← giro que pide el plan (anticipación)
              + k_heading · error_de_rumbo  ← corrige hacia dónde apunta
              − k_cross · cross_track       ← si está a la derecha, gira a la izquierda
              (saturado a ±turn_rate_max)

brake_asym = turn_rate_cmd / turn_rate_max   (positivo = giro a la derecha)
brake_sym  = k_along · along_track, entre 0 y sym_brake_max   (frena si va adelantado)
```

Ejemplos calculados con la librería (`turn_rate_max` = 0.3 rad/s y el resto de las ganancias
por defecto). El plan pide girar a la derecha a 0.05 rad/s:

| Situación | `turn_rate_cmd` | `brake_asym` | `brake_sym` |
|---|---|---|---|
| Justo sobre la referencia | 0.050 | 0.167 | 0 |
| 10 m a la derecha y apuntando 0.1 rad a la izquierda | 0.05 + 0.05 − 0.02 = 0.080 | 0.267 | 0 |
| Lo mismo, pero 30 m adelantado | 0.080 | 0.267 | 0.300 |
| 20 m a la izquierda y apuntando 0.2 rad a la derecha | 0.05 − 0.10 + 0.04 = −0.010 | −0.033 | 0 |

El controlador **supone que la tasa de giro es proporcional al freno asimétrico**: con
`brake_asym = 1` el CanSat gira a `turn_rate_max`. Eso hay que medirlo (10.6).

El freno simétrico frena el avance, pero también cambia la velocidad y el descenso, que la
guía supone conocidos. Las re-planificaciones corrigen esa diferencia.

### 10.2 Mezcla: de dos comandos a dos frenos

Un parafoil gira hacia el lado del freno que se tira. Positivo = giro a la derecha = tirar del
freno **derecho**. El simétrico se suma a los dos. Si alguno pasa de 1, se le resta lo mismo a
los dos: se pierde algo de freno simétrico, pero se conserva la diferencia, que es el giro.

```c
#include <math.h>

typedef struct {
    float left, right; /* freno [0..1]: 0 = suelto, 1 = a fondo */
} brakes;

static brakes mix_brakes(float asym, float sym)
{
    brakes b;
    b.right = sym + fmaxf(asym, 0.0f);
    b.left = sym + fmaxf(-asym, 0.0f);
    float over = fmaxf(fmaxf(b.left, b.right) - 1.0f, 0.0f); /* prioridad al giro */
    b.left = fminf(fmaxf(b.left - over, 0.0f), 1.0f);
    b.right = fminf(fmaxf(b.right - over, 0.0f), 1.0f);
    return b;
}
```

| `brake_asym` | `brake_sym` | izquierdo | derecho |
|---|---|---|---|
| 0 | 0 | 0 | 0 |
| +0.27 | 0 | 0 | 0.27 |
| −0.5 | 0 | 0.5 | 0 |
| +0.27 | 0.3 | 0.3 | 0.57 |
| +1 | 0.5 | 0 | 1 |

### 10.3 De freno a pulso: calibración de cada servo

Un servo de 180° como el MG90S va a una posición según el ancho del pulso, que se repite cada
20 ms (50 Hz). En general el rango es de 1000 a 2000 µs (algunos llegan de 500 a 2400). Cada
servo se calibra con dos números: el pulso con la línea **suelta** y el pulso con el freno **a
fondo**. Si los servos están montados en espejo, uno va a tener `us_full < us_released`, y eso
alcanza para invertirlo.

```c
#include <stdint.h>

typedef struct {
    uint16_t us_released; /* pulso con la línea suelta [µs] */
    uint16_t us_full;     /* pulso con el freno a fondo [µs] */
} servo_cal;

static uint16_t brake_to_us(const servo_cal *c, float brake)
{
    float us = (float)c->us_released + brake * ((float)c->us_full - (float)c->us_released);
    return (uint16_t)(us + 0.5f);
}
```

### 10.4 Implementación en el STM32F411 (HAL)

**Configuración del timer (CubeMX/CubeIDE)**, con el reloj a 100 MHz. TIM3 cuelga de APB1, y
con el prescaler de APB1 en 2 el timer recibe 100 MHz:

| Parámetro | Valor | Por qué |
|---|---|---|
| Timer | TIM3, canales 1 y 2 en *PWM Generation* | |
| Pines | PA6 = TIM3_CH1 (freno izquierdo), PA7 = TIM3_CH2 (freno derecho) | |
| Prescaler (PSC) | 99 | 100 MHz / 100 = 1 MHz → 1 tick = 1 µs |
| Counter Period (ARR) | 19999 | 20 000 µs = 50 Hz |
| Pulse | 0 al inicio | se fija desde el código |

Si PA6/PA7 ya se usan (son SPI1 en la Black Pill), sirve TIM4 con PB6/PB7 y los mismos
valores. Con un tick de 1 µs, el valor de comparación **es** el ancho del pulso en µs.

```c
#include "stm32f4xx_hal.h"

extern TIM_HandleTypeDef htim3; /* lo genera CubeMX */

/* Valores de ejemplo: medirlos con el procedimiento de 10.6. */
static const servo_cal SERVO_LEFT = {1000, 1800};
static const servo_cal SERVO_RIGHT = {2000, 1200}; /* montado en espejo */

void set_brakes(float asym, float sym)
{
    brakes b = mix_brakes(asym, sym);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, brake_to_us(&SERVO_LEFT, b.left));
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, brake_to_us(&SERVO_RIGHT, b.right));
}

void servos_init(void)
{
    set_brakes(0.0f, 0.0f); /* fijar la posición antes de arrancar el PWM */
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
}

/* El resto de las funciones de plataforma de 9.6 */
float time_s(void) { return (float)HAL_GetTick() * 0.001f; }
void wait_ms(int ms) { HAL_Delay((uint32_t)ms); }
```

El PWM lo genera el timer por hardware. Mientras `pg_replan()` calcula, los servos mantienen
la última posición.

**Compilar la librería para el F411** (Cortex-M4 con FPU de precisión simple):

```sh
make CC=arm-none-eabi-gcc AR=arm-none-eabi-ar PG_N=21 \
     CFLAGS="-O2 -mcpu=cortex-m4 -mthumb -mfloat-abi=hard -mfpu=fpv4-sp-d16"
```

Después hay que agregar `build/libparafoil_guidance.a` e `include/` al proyecto de CubeIDE,
con el mismo `-DPG_N=21` y el mismo `-mfloat-abi=hard` que el resto del proyecto. Ocupa
~48 KB de flash (el F411 tiene 512 KB).

### 10.5 Hardware de los MG90S

- **Alimentación aparte:** 5 V de un BEC o regulador de 2–3 A, **no** del regulador de 3.3 V de
  la placa. Cada MG90S puede pedir picos de ~0.7 A al arrancar o si queda forzado, y una caída
  de tensión resetea el STM32.
- **Masa común** entre el BEC, los servos y el STM32. Sin ella, la señal no tiene referencia.
- **Capacitor** de 470–1000 µF cerca de los servos, para absorber los picos.
- **Señal:** los 3.3 V del STM32 alcanzan para el MG90S.
- **Recorrido de la línea:** con un brazo de radio r girando 180°, la línea recorre unos
  2·r. Con una polea de radio r, π·r. Por ejemplo, una polea de 10 mm da ~3 cm. Hay que medir
  cuántos cm de freno necesita el canopy para girar fuerte y elegir la polea en consecuencia.
  El torque del MG90S (~2 kg·cm) sobra para un CanSat de 500 g.

### 10.6 Calibración

**En tierra, con el CanSat armado:**

1. Para cada servo, buscar con pulsos de prueba `us_released` (la línea apenas sin tensión) y
   `us_full` (freno a fondo, sin que el servo quede forzado contra un tope: si zumba, está
   forzado).
2. **Verificar el signo:** `set_brakes(+0.5f, 0)` tiene que tirar del freno **derecho**, y
   `set_brakes(0, 0.5f)` de los dos por igual. Si está al revés, el CanSat corrige hacia el
   lado equivocado y se aleja en espiral.

**En vuelos de prueba** (con el giróscopo de la IMU registrando la tasa de giro):

3. Volar tramos de 5–10 s con `brake_asym` fijo en 0, ±0.25, ±0.5 y ±1, y anotar la tasa de giro
   media de cada uno.
4. La tasa con `brake_asym = 1` es la tasa máxima real. Ponerla en `cp.turn_rate_max` (el
   controlador la usa para pasar de rad/s a freno).
5. En el planificador, `p.turn_rate_max` conviene que sea menor, por ejemplo el 75 % de la real.
   Así el plan no usa todo el giro y al controlador le queda margen para corregir.
6. Si la tasa no crece de forma aproximadamente lineal con `brake_asym`, reemplazar
   `brake_asym = turn_rate_cmd / turn_rate_max` por una tabla interpolada con lo medido,
   usando `out.turn_rate_cmd`.

### 10.7 Extras recomendados (no están en la librería)

- **Modo de falla:** si se pierde el GPS por más de ~3 s, o no hay plan, poner un giro suave
  (`set_brakes(0.3f, 0)`). Así queda en espiral cerca de donde estaba, en vez de alejarse
  en línea recta.
- **Flare:** a 2–3 m del suelo, los dos frenos a fondo (`set_brakes(0, 1.0f)`) reducen la
  velocidad del impacto. Necesita una altura precisa (barómetro bien referenciado o un
  sensor de distancia): con la altura del GPS no es confiable.
- **Limitar la velocidad del servo:** si los cambios bruscos de comando hacen oscilar al
  CanSat, limitar cuánto cambia cada freno por ciclo (por ejemplo, 0.05 por ciclo a 20 Hz).

### 10.8 RAM y tiempo en el STM32F411

El F411 tiene **128 KB de RAM**. Valores medidos compilando en 32 bits:

| `PG_N` | `pg_guidance` (estático) | heap de QOCO | Total aprox. |
|---|---|---|---|
| 31 | 9.7 KB | 102 KB | ~112 KB + pila + resto del programa: **no entra con holgura** |
| 21 | 6.6 KB | 68.5 KB | ~75 KB: **entra** |

Con `PG_N=21` el lazo de 9.6 aterrizó igual de bien en las simulaciones (media de 2.4–3.0 m
en los casos con viento). **Usar `PG_N=21` en el F411.**

- **Heap y pila en el linker script** (`STM32F411CEUX_FLASH.ld`): CubeIDE trae
  `_Min_Heap_Size = 0x200` (512 bytes). Subirlo a `0x13000` (~76 KB), y `_Min_Stack_Size` a
  `0x1000` (4 KB), así el linker avisa si no entra. Después, confirmar en la placa con
  `pg_heap_peak()` (después de `pg_guidance_init`) que el valor real coincide.
- **Tiempo por iteración:** medirlo con el contador de ciclos:

  ```c
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

  uint32_t c0 = DWT->CYCCNT;
  pg_guidance_iterate(&g);
  float ms = (float)(DWT->CYCCNT - c0) / 100000.0f; /* a 100 MHz */
  ```

  Con eso se elige `rp.max_iter` para que un re-plan no tarde más de lo aceptable. Mientras
  re-planifica, el controlador no corre (los servos quedan quietos), y a 5 m/s de descenso
  cada segundo son 5 m.

## 11. Problemas comunes

- **`plan.eps` de varios m/s:** el plan no es volable. O el blanco no es alcanzable (9.5), o
  `alpha3` es muy chico para la velocidad del vehículo (nota de la sección 5).

- **`PG_ERROR_INPUT` al empezar:** `altitude`, `airspeed` o `sink_rate` ≤ 0. Pasa, por
  ejemplo, si la altura del blanco está mal cargada, o con el GPS quieto en tierra.
- **El viento nunca es válido:** el parafoil vuela recto. Hace falta un giro amplio (o bajar
  `min_spread`).
- **Aterriza desplazado de forma sistemática:** revisar el origen (lat/lon del blanco), el
  signo del viento (hacia dónde va, no de dónde viene) y que el rumbo esté en radianes y
  respecto del Norte geográfico.
- **`PG_ERROR_SOLVER`:** pasa raramente en `float`, lejos del blanco. Se conserva la última
  solución válida. Re-planificar más tarde suele resolverlo.
- **Oscilaciones al seguir la trayectoria:** bajar `k_heading` y `k_cross`. Las ganancias por
  defecto son ilustrativas, como el controlador del paper.
