# Informe: `PG_N` en sistemas STM32F411, ESP32, RP2350

[← README](../README.md)

Cuántos nodos (`PG_N` = 6, 11, 16, 21, 26, 31) conviene usar en cada placa, medido con el
[banco de pruebas](../banco/README.md). El banco corre en la placa la guía completa y simula vuelos
enteros: 6 N × 50 vuelos por placa, 900 vuelos en total.

## Resumen

- **Recomendación: `PG_N = 16` en las tres placas.** Es el N más chico que planea la misma ruta
  que N=31, y en las tres aterriza a ~5 m del blanco de media.
- **Velocidad:**
  - El **ESP32** es la placa más rápida.
  - La **RP2350** tarda un 20 % más.
  - El **STM32F411**, 2.5 veces más.
- **La velocidad la pone el reloj.** Las tres placas hacen ~0.33 operaciones `float` por ciclo,
  así que la guía tarda en proporción inversa a los MHz: 240 MHz el ESP32, 150 la RP2350 y 100
  el F411.
- **Memoria:**
  - En las tres entran todos los N.
  - En el STM32F411, N=31 deja apenas 3.7 KB libres; la RP2350 es la que más margen tiene.
- **El límite real es la latencia del re-plan.** Mientras el peor re-plan dure menos de ~2 s,
  la precisión es la misma en todas las placas.
  - Por encima de ~3 s, la guía empieza a rechazar planes y el vuelo falla.
  - Eso pasa en el STM32F411 desde N=26 (17–31 m de media). **En el F411, no pasar de N=16.**
  - [docs/guia.md](guia.md) 10.8 sugería N=21 porque entra en la RAM.
- **El solver en `float` a veces falla:** en 52 de 6270 re-plans en vuelo, casi todos en el
  STM32F411 con N grande, y en un plan en frío de la RP2350. La guía sigue con el plan anterior.

| | STM32F411 | ESP32 | RP2350 |
|---|---|---|---|
| Reloj | 100 MHz | 240 MHz | 150 MHz |
| Primer plan CanSat, N=16 | 4.0 s | 1.45 s | 1.73 s |
| Peor re-plan en vuelo, N=16 | 2.0 s | 0.72 s | 0.83 s |
| RAM libre con N=16 | 58 KB | 224 KB | 426 KB |
| Distancia media al blanco, N=16 | 5.0 m | 5.6 m | 5.6 m |
| N máximo con buena precisión | **16** | **31** | **31** |

## `PG_N`

La guía no calcula una curva continua: calcula la trayectoria en **`PG_N` instantes** (nodos)
repartidos de forma pareja entre ahora y el aterrizaje. Entre nodo y nodo, la velocidad cambia
de forma lineal. El paso entre nodos sale de dividir el tiempo de vuelo que queda en `PG_N − 1`
tramos:

```
dt = tiempo_hasta_el_suelo / (PG_N − 1)
```

![Nodos del plan con PG_N = 6 y 31](informe/img/nodos.png)

- **Qué cambia con N:**
  - Con 6 nodos el plan solo puede doblar cada 20 s; con 31, cada 3.4 s.
  - Con N ≤ 11 la malla no alcanza a representar giros cerrados y el plan elige una ruta con un
    solo giro amplio. Desde N=16 planea la misma ruta que N=31.
- **Qué cuesta:** la RAM crece ~3.6 KB por nodo, de 20 KB (N=6) a 109 KB (N=31), y el tiempo de
  cálculo crece algo más rápido que N.
- **Al compilar:** `PG_N` se fija al compilar (`make PG_N=16`), porque define el tamaño de todos
  los arrays y del problema de optimización (ver `include/pg_config.h`).

## Cómo se midió

**En una placa el tiempo de cálculo importa:** mientras la guía calcula, el parafoil vuela con
los frenos congelados, el controlador no corre y se pierden fixes del GPS. El banco simula
exactamente eso, porque el tiempo medido en la placa se le descuenta al vuelo. Así, la
precisión medida ya incluye lo lenta que es cada placa.

| | STM32F411 | ESP32 | RP2350 |
|---|---|---|---|
| Placa | Black Pill | DevKit (ESP32 clásico) | Pico 2 |
| CPU | Cortex-M4F @ 100 MHz | Xtensa LX6 @ 240 MHz (se usa 1 de los 2 núcleos) | Cortex-M33F @ 150 MHz (se usa 1 de los 2 núcleos) |
| SRAM | 128 KB (115 KB libres para la guía, medido) | 520 KB (281 KB libres para la guía, medido) | 520 KB (483 KB libres para la guía, medido) |
| FPU | `float` | `float` | `float` (y coprocesador para `double`) |
| Compilador | arm-none-eabi-gcc 16.2 `-O2` | xtensa-esp-elf-gcc 15.2 (ESP-IDF 6.1) `-O2` | arm-none-eabi-gcc 16.2 (pico-sdk 2.3) `-O2` |

Qué corre en cada placa, para cada N:

1. **Potencia de cálculo:** microbenchmarks de las operaciones que usa el solver:
   - multiplicación y suma en `float` y en `double`;
   - división y raíz en `float`;
   - enteros y copia de memoria;
   - lectura con índices desordenados, como en las matrices ralas.
2. **Memoria:**
   - la RAM que pide la guía (struct + heap de QOCO);
   - el heap que queda libre;
   - la pila máxima usada.
3. **Planes en frío,** 5 repeticiones:
   - **Del paper:** 400 m N, 400 m E, 1200 m, viento variable con la altura.
4. **Vuelos simulados completos:** 5 escenarios × 10 vuelos, con GPS ruidoso.
   - Primero, un giro de 360° para estimar el viento.
   - Después, el controlador a 20 Hz y un re-plan con cada fix del GPS.
   - Los escenarios: tres liberaciones con viento de 4–4.7 m/s, una sobre el blanco sin
     viento, y una con cizalladura y ráfagas. Detalle en [banco/README.md](../banco/README.md).

Todos los números de este informe salen de `docs/informe/img/tablas_plataformas.md`.

## Velocidad

![Velocidad por placa](informe/img/plataformas_tiempo.png)

| Primer plan CanSat | PG_N=6 | PG_N=11 | PG_N=16 | PG_N=21 | PG_N=26 | PG_N=31 |
|---|---|---|---|---|---|---|
| STM32F411 | 1.3 s | 2.4 s | 4.0 s | 5.1 s | 6.3 s | 7.6 s |
| ESP32 | 0.54 s | 1.0 s | 1.45 s | 2.05 s | 2.53 s | 3.0 s |
| RP2350 | 0.60 s | 1.16 s | 1.73 s | 2.34 s | 2.74 s | 3.69 s |

| Peor re-plan en vuelo | PG_N=6 | PG_N=11 | PG_N=16 | PG_N=21 | PG_N=26 | PG_N=31 |
|---|---|---|---|---|---|---|
| STM32F411 | 0.72 s | 1.40 s | 2.01 s | 2.73 s | 3.82 s | 5.14 s |
| ESP32 | 0.28 s | 0.48 s | 0.72 s | 1.12 s | 1.30 s | 1.49 s |
| RP2350 | 0.33 s | 0.53 s | 0.83 s | 1.10 s | 1.26 s | 1.93 s |

- **Orden de las placas:** el **ESP32** es la más rápida con cualquier N. La **RP2350** tarda un
  8–23 % más y el **STM32F411**, 2.4–2.8 veces más.
- **Las tres curvas son paralelas:** el costo crece con N de la misma forma en todas las placas.
- **Lo que significa en vuelo:** a 5 m/s de descenso, un re-plan de 1 s equivale a 5 m de altura
  volando con los frenos congelados. El peor re-plan del F411 con N=31 son 26 m.
- **El salto de la RP2350 en N=21** (escenario del paper) no es de velocidad: es la iteración en
  la que falló el solver (ver [Fallas del solver](#fallas-del-solver)).

## Potencia de cálculo

![Potencia de cálculo](informe/img/plataformas_cpu.png)

- **Por ciclo de reloj, las tres rinden igual en `float`:** ~0.33 operaciones por ciclo. Por eso
  la velocidad de la guía la decide el reloj y no la arquitectura.
  - El ESP32 gana por tener 240 MHz.
  - La guía en la RP2350 (150 MHz) es 1.2 veces más lenta, y en el F411 (100 MHz), 2.5 veces.
- **División y raíz:** la RP2350 y el F411 las tienen en hardware y el ESP32 no. La RP2350 es 2–3
  veces más rápida que el ESP32 en estas operaciones, y eso le compensa en parte el menor reloj.
  Igual pesan poco, porque el solver las usa poco.
- **Lectura dispersa:** el ESP32 es el más rápido y el F411 el más lento (3 veces), en parte
  porque el F411 ejecuta desde una flash con estados de espera. Es lo que más usa el solver,
  junto con la multiplicación-suma.
- **`double`:** es inusable en las tres; se emula por software o, en la RP2350, con un
  coprocesador lento. Por eso la librería está escrita en `float`.
- **`memcpy` del F411:** es lentísimo (17 MB/s, 23 veces más lento que el ESP32). La biblioteca
  de C "nano", que se usa para ahorrar flash, copia de a un byte. A la guía casi no le afecta,
  porque copia poco.
- **Para estimar una placa nueva:** la relación entre las placas en la guía (1 : 1.2 : 2.5)
  coincide con la de su `float` multiplicación-suma (1 : 1.6 : 2.5) y su lectura dispersa
  (1 : 1.5 : 2.9). Con esas dos pruebas de `cpu_bench` alcanza para estimar cuánto va a tardar
  la guía en una placa nueva, sin correr todo el banco.

## Memoria

![Memoria por placa](informe/img/plataformas_memoria.png)

| RAM que usa la guía / libre | PG_N=6 | PG_N=11 | PG_N=16 | PG_N=21 | PG_N=26 | PG_N=31 |
|---|---|---|---|---|---|---|
| STM32F411 | 20 / 95 KB | 38 / 76 KB | 56 / 58 KB | 73 / 40 KB | 91 / 22 KB | 109 / **3.7 KB** |
| ESP32 | 20 / 261 KB | 38 / 243 KB | 56 / 224 KB | 73 / 206 KB | 91 / 188 KB | 109 / 169 KB |
| RP2350 | 20 / 463 KB | 38 / 444 KB | 56 / 426 KB | 73 / 408 KB | 91 / 390 KB | 109 / 372 KB |

- **La guía pide lo mismo en las tres:** ~3.6 KB por nodo, casi todo heap del solver QOCO.
- **Entran todos los N en las tres.** En el F411, N=31 deja apenas 3.7 KB para el resto del
  programa (sensores, telemetría, logging), así que en la práctica no sirve. La RP2350 es la que
  más margen deja.
- **Pila:** llega como máximo a 2.0–2.8 KB en las tres placas, con cualquier N.

## Efecto en el vuelo

![Efecto en el vuelo](informe/img/plataformas_vuelo.png)

| Distancia media al blanco | PG_N=6 | PG_N=11 | PG_N=16 | PG_N=21 | PG_N=26 | PG_N=31 |
|---|---|---|---|---|---|---|
| STM32F411 | 5.9 m | 4.8 m | 5.0 m | 6.7 m | **17.0 m** | **30.6 m** |
| ESP32 | 5.0 m | 5.1 m | 5.6 m | 5.6 m | 4.8 m | 4.9 m |
| RP2350 | 5.0 m | 4.8 m | 5.6 m | 5.1 m | 4.6 m | 5.5 m |

| Tiempo con los frenos congelados, por vuelo de ~100 s | PG_N=6 | PG_N=11 | PG_N=16 | PG_N=21 | PG_N=26 | PG_N=31 |
|---|---|---|---|---|---|---|
| STM32F411 | 2.6 s | 5.4 s | 8.7 s | 11.9 s | 19.8 s | 28.3 s |
| ESP32 | 1.1 s | 2.0 s | 3.2 s | 4.3 s | 5.8 s | 7.1 s |
| RP2350 | 1.2 s | 2.3 s | 3.8 s | 5.2 s | 6.9 s | 8.7 s |

| Re-plans rechazados (plan no volable) | PG_N=6 | PG_N=11 | PG_N=16 | PG_N=21 | PG_N=26 | PG_N=31 |
|---|---|---|---|---|---|---|
| STM32F411 | 4 de 312 | 1 de 343 | 1 de 348 | 3 de 353 | **172 de 494** | **235 de 552** |
| ESP32 | 0 de 301 | 0 de 301 | 0 de 310 | 5 de 327 | 2 de 342 | 0 de 341 |
| RP2350 | 0 de 301 | 0 de 303 | 0 de 314 | 3 de 336 | 0 de 341 | 0 de 351 |

### ESP32 y RP2350: la demora no afecta la precisión

- **Precisión:** con cualquier N aterrizan a 4.6–5.6 m de media, aunque pierden hasta 7–9 s de
  control por vuelo (con N=31). Los re-plans corrigen lo que se desvió mientras los frenos
  estaban congelados.
- **Sin viento sí se nota un poco.** En el escenario "sobre el blanco sin viento", la distancia
  sube con N: en el ESP32, de 3.8 m (N=6) a 7.2 m (N=31). Sin viento, el parafoil gira en
  espiral sobre el blanco, y los segundos sin control pesan más.
- **Un vuelo sensible a la demora.** La corrida 6 del escenario con ráfagas termina a ~27 m con
  N=16 y N=21, en las dos placas por igual. Es reproducible: en ese vuelo los re-plans de
  0.7–1.1 s caen en un mal momento de las ráfagas. Con N=26 y N=31 los re-plans quedan
  desfasados de otra manera y ese vuelo sale bien. La demora no empeora el promedio, pero puede
  convertir un vuelo difícil en uno malo.

### STM32F411: la demora que rompe el plan

- **Cómo se rompe:** cuando un re-plan tarda varios segundos, el parafoil sigue volando con los
  frenos congelados.
  1. El plan nuevo se calculó para una posición que ya quedó atrás.
  2. Desde la posición real, la guía no encuentra una trayectoria volable y la rechaza
     (holgura ε ≥ 1 m/s).
  3. Se sigue con el plan viejo, se vuelve a calcular, se pierde más tiempo... y se arma una
     cascada.
- **El umbral:**
  - Hasta N=16 (peor re-plan de 2 s, ~9 s congelados por vuelo) casi no hay rechazos y la
    precisión es la misma que en las otras placas.
  - Con N=21 (2.7 s, ~12 s congelados) empieza a empeorar: 6.7 m de media.
  - Con N=26 y N=31 (3.8–5.1 s, 20–28 s congelados, el 20–28 % del vuelo) se rechaza entre un
    tercio y casi la mitad de los re-plans, y la precisión se derrumba.
- **Dónde pega más:** en el escenario `40N_60E_w4E`, donde el parafoil se suelta cerca del
  blanco y tiene poco margen para corregir. Ahí la media es 52 m con N=26 y 109 m con N=31.
  Los escenarios que arrancan lejos, como `200N_150W` o `300S_250W`, casi no se afectan.
- **Ya pasa con N=6 en un vuelo.** La corrida 0 de `200N_150W_w4.7` aterrizó a 48 m, contra
  7.5 m en el ESP32 y la RP2350: el primer plan tardó 1.45 s y desató la misma cascada, con 4
  re-plans rechazados.

## Fallas del solver

El solver QOCO trabaja en `float` y a veces no converge (`PG_ERROR_SOLVER`). Cuando pasa, la guía
conserva la última solución válida.

| Re-plans en vuelo con falla del solver | PG_N=6 | PG_N=11 | PG_N=16 | PG_N=21 | PG_N=26 | PG_N=31 |
|---|---|---|---|---|---|---|
| STM32F411 | 0 de 312 | 0 de 343 | 2 de 348 | 6 de 353 | 12 de 494 | 28 de 552 |
| ESP32 | 0 de 301 | 0 de 301 | 0 de 310 | 0 de 327 | 0 de 342 | 1 de 341 |
| RP2350 | 0 de 301 | 0 de 303 | 0 de 314 | 1 de 336 | 0 de 341 | 2 de 351 |

- **En vuelo:** fallaron 52 de 6270 re-plans (0.8 %). Casi todos fueron en el STM32F411 y crecen
  con N, junto con la demora: después de varios segundos con los frenos congelados, el parafoil
  queda en situaciones más difíciles de resolver. Con N ≤ 16 son casi nulas en las tres placas.
- **En un plan en frío de la RP2350** (escenario del paper, N=21):
  - Las primeras 21 iteraciones dan los mismos costos que en el ESP32, con 4 cifras iguales. En
    la 22, el solver no convergió y el plan quedó a 272 m del blanco.
  - Es una diferencia de redondeo en `float` propia de esa plataforma: otro compilador y otras
    rutinas matemáticas. Los otros 35 planes en frío de las tres placas salieron bien.
- **Lección:** el software de vuelo tiene que tratar `PG_ERROR_SOLVER` como algo que puede
  pasar, y seguir con el plan anterior (ver [docs/guia.md](guia.md), tabla de estados y
  sección 10). En vuelo no es grave, porque el re-plan siguiente arranca desde la última
  solución válida.

## Conclusiones

| | STM32F411 | ESP32 | RP2350 |
|---|---|---|---|
| Velocidad (guía, relativa) | 2.5× | **1×** | 1.2× |
| N máximo que entra en RAM | 31 (con 3.7 KB libres) | 31 (169 KB libres) | 31 (372 KB libres) |
| N máximo con buena precisión | **16** | **31** | **31** |
| N recomendado | **11–16** | **16** | **16** |

1. **La velocidad la pone el reloj.** Las tres placas hacen ~0.33 operaciones `float` por ciclo,
   así que la guía tarda en proporción inversa a los MHz. El `float` multiplicación-suma y la
   lectura dispersa de `cpu_bench` alcanzan para estimar cuánto va a tardar en una placa nueva.
2. **La memoria no es el límite.** En las tres entran todos los N. La guía usa lo mismo en todas
   (~3.6 KB por nodo); lo que cambia es cuánto queda para el resto del programa.
3. **El límite es la latencia del re-plan.** Por debajo de ~2 s (≈10 m de descenso a 5 m/s), la
   precisión es la misma en todas las placas. Por encima de ~3 s, la guía rechaza planes, el
   solver falla más seguido y el vuelo falla. Por eso el STM32F411 debe usar N ≤ 16, y el ESP32
   y la RP2350 aguantan N=31.
4. **N=16 es la recomendación general:** es el N más chico que planea la misma ruta que N=31, y
   en las tres placas aterriza a ~5 m.
5. **Elección de placa:**
   - El **ESP32** es el más rápido.
   - La **RP2350** es casi igual de rápida y tiene el doble de RAM libre.
   - El **STM32F411** sirve con N ≤ 16, con menos margen de tiempo y de memoria.
6. **Mejoras posibles, no medidas:**
   - correr la guía en el segundo núcleo (ESP32 y RP2350), para que el control no se detenga
     nunca;
   - subir el reloj de la RP2350 a 200 MHz;
   - en el F411, limitar las iteraciones de cada re-plan para acotar la latencia.

**Límite de estas conclusiones:** el simulador es cinemático y simple. Puede subestimar el valor de un plan más fino, por ejemplo con viento
que cambia mucho con la altura o con giros más lentos.

## Cómo repetirlo

```sh
banco/tools/run_board.sh stm32f411            # Black Pill por DFU
banco/tools/run_board.sh esp32 /dev/ttyUSB0
banco/tools/run_board.sh rp2350 /dev/ttyACM0
python3 docs/informe/make_report.py docs/informe/datos docs/informe/img
```

- **Datos:** cada placa deja sus datos en `docs/informe/datos/<placa>/N<n>/`. `make_report.py` arma
  los gráficos y las tablas con todas las que encuentre.
- **Variables:** `NS="6 11 16 21 26 31"` y `RUNS=10`.
- **Detalles por placa:** cómo grabar, puertos y problemas conocidos están en
  [banco/README.md](../banco/README.md).
