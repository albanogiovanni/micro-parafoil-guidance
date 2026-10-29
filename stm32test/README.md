# stm32test: banco de pruebas en STM32F411

[← README](../README.md)

Firmware que simula **vuelos completos dentro de la placa** y mide lo que importa para
volar: cuánto tarda cada parte de la guía (velocidad de cálculo), cuánto tarda en
reaccionar (primer plan, re-planificaciones, ciclos de control perdidos) y dónde aterriza
(precisión). No necesita sensores ni servos: solo la placa y una conexión serie.

Es bare-metal, sin HAL ni CubeMX: se compila con `arm-none-eabi-gcc` y `make`.

## Qué corre en la placa

| Parte | Archivo | Qué hace |
|---|---|---|
| Simulador ("planta") | `src/sim.c` | parafoil cinemático: velocidad y descenso según la densidad (Ec. 6) y el freno simétrico, giro con retardo de primer orden, viento con cizalladura y ráfagas, GPS con ruido |
| Software de vuelo | `src/flight.c` | el lazo del CanSat de [docs/guia.md](../docs/guia.md) 9.6: giro de 360° para estimar el viento, primer plan contra el viento, controlador a 20 Hz y `pg_replan` con cada fix |
| Banco | `src/main.c` | memoria, plan en frío y los vuelos de cada escenario |
| Plataforma | `src/platform_stm32.c`, `startup.c`, `syscalls.c` | reloj a 100 MHz, UART, log en flash, contador de ciclos DWT, LED |

**El tiempo de cálculo cuenta en el vuelo.** Cuando la guía calcula (primer plan o
re-plan), el tiempo medido con el contador de ciclos se le descuenta al vuelo: el vehículo
sigue volando con los frenos congelados, el controlador no corre y los fixes del GPS que
llegan mientras tanto se pierden. Igual que en el vuelo real con `pg_replan` bloqueante.
Así la precisión medida en la placa ya incluye el efecto de su velocidad.

### Pruebas

1. **Memoria:** `sizeof(pg_guidance)`, heap pedido por QOCO, RAM libre entre heap y pila.
2. **Plan en frío** del ejemplo de la guía 9.2 (40 m N, 60 m E, 500 m, viento 4 m/s): cada
   iteración SCP con su etapa, costo, iteraciones de QOCO y tiempo; después se repite 5 veces
   para ver la dispersión. Sirve también para comparar el resultado numérico con la PC.
3. **Vuelos simulados**, `RUNS` corridas por escenario con ruido distinto:

| Escenario | Liberación | Viento | Extra |
|---|---|---|---|
| `40N_60E_w4E` | 40 m N, 60 m E | 4 m/s al Este | |
| `200N_150W_w4.7` | 200 m N, 150 m O | 4.7 m/s | |
| `300S_250W_w4` | 300 m S, 250 m O | 4 m/s | |
| `sobre_blanco_sin_viento` | sobre el blanco | 0 | |
| `cizalladura_rafagas` | 40 m N, 60 m E | 4 m/s, 40 % menos en el suelo | ráfagas de 0.8 m/s, giro más lento (τ = 1 s) |

Todos: 500 m de altura, airspeed 8 m/s, descenso 5 m/s, giro máximo 0.3 rad/s, GPS a 1 Hz
con ±1 m y ±0.3 m/s. Los cuatro primeros son los de la tabla de la guía (9.6). Se cambian en
`SCENARIOS[]` de `src/main.c`.

### Qué se mide en cada vuelo

| Columna (`runs.csv`) | Qué es |
|---|---|
| `dist_m` | distancia del punto de contacto al blanco [m] |
| `rumbo_err_deg` | rumbo al tocar tierra respecto de contra el viento [°] |
| `t_primer_plan` | instante en que el primer plan queda listo (incluye el giro de estimación) [s] |
| `plan_ms`, `plan_it` | tiempo e iteraciones SCP del primer plan |
| `scp_ms_media`, `scp_ms_max` | tiempo de cada iteración SCP (un SOCP de QOCO) |
| `replans`, `replans_ok/eps/err` | re-plans hechos, aceptados, rechazados por ε ≥ 1 m/s, fallidos |
| `replan_ms_media`, `replan_ms_max` | latencia de `pg_replan` completo: el **tiempo de reacción** |
| `ctrl_us_*`, `wind_us_media` | `pg_controller_update` y `pg_wind_update` [µs] |
| `bloqueo_max_ms`, `bloqueo_total_s` | tiempo con los frenos congelados por cálculo |
| `ctrl_perdidos` | ciclos del controlador de 50 ms que no corrieron por estar calculando |
| `cross_media_m`, `cross_max_m` | error lateral respecto de la referencia durante el seguimiento |
| `viento_err` | error del viento estimado al hacer el primer plan [m/s] |

Al final: pila máxima usada (la pila se pinta en el reset) y pico del heap.

## Hardware

- **STM32F411CE "Black Pill"** (por defecto) o **Nucleo-F411RE** (`make BOARD=nucleo`). El
  reloj sale del HSI interno (16 MHz → PLL → 100 MHz), así que no importa el cristal.
- **Salida serie a 115200 8N1**, por USART1 (**PA9** = TX) y USART2 (**PA2** = TX) a la vez:
  - Nucleo: PA2 ya va al ST-Link, aparece como `/dev/ttyACM0`.
  - Black Pill: un adaptador USB-serie de 3.3 V con su RX en **PA9** (o PA2) y GND común
    (`/dev/ttyUSB0`).
- **LED:** encendido mientras corre; al terminar parpadea **lento** si todo anduvo y
  **rápido** si hubo una falla (sin memoria, algún vuelo sin plan o HardFault).

## Compilar y grabar

```sh
cd stm32test
make                       # build/arm/stm32test.elf, .bin y .hex
make flash                 # Black Pill por USB DFU (dfu-util)
make flash FLASHER=stlink  # con ST-Link y st-flash
make flash FLASHER=openocd # con ST-Link y OpenOCD (Nucleo o Black Pill por SWD)
```

DFU en la Black Pill: con el USB conectado, mantener **BOOT0**, pulsar y soltar **NRST**,
soltar BOOT0, y `make flash`. Después pulsar NRST para que arranque el firmware.

La librería se compila sola con el Makefile de la raíz, en `build/arm/pg/`, con los mismos
`PG_N` y flags de FPU (`-mcpu=cortex-m4 -mfloat-abi=hard -mfpu=fpv4-sp-d16`).

Opciones (cualquier combinación; cambiar una recompila lo necesario):

| Variable | Defecto | Qué cambia |
|---|---|---|
| `PG_N` | 21 | nodos de la guía. 31 necesita ~102 KB de heap: no entra con holgura (ver guía 10.8) |
| `RUNS` | 3 | corridas por escenario |
| `TRACE` | 0 | `1` manda una línea `TRK` por cada fix (posición real y de referencia, frenos, tiempo de cálculo) |
| `BOARD` | `blackpill` | `nucleo` para el LED en PA5 |
| `FLASHER` | `dfu` | `stlink` u `openocd` |

## Leer los resultados

```sh
python3 tools/capture.py /dev/ttyACM0     # pip install pyserial; pulsar NRST
python3 tools/capture.py /dev/ttyUSB0 --plot   # con make TRACE=1 y matplotlib: un PNG por vuelo
```

Muestra la salida, se detiene en `FIN` y guarda en `logs/<fecha>/`: `log.txt`, `plan.csv`,
`runs.csv`, `summary.csv` y, con `TRACE=1`, `trace.csv`. También sirve cualquier terminal
serie (`picocom -b 115200 /dev/ttyACM0`).

## Ver los resultados sin adaptador serie (solo con el USB)

Todo lo que sale por la UART se graba también en el **último sector de la flash** (sector 7,
0x08060000, 128 KB) y se lee después por DFU, con el mismo cable USB que se usa para grabar.

1. `make flash`. Al terminar, el firmware arranca solo y corre el banco (LED encendido).
2. Esperar a que el LED **parpadee**: lento = OK, rápido = falla. Con los valores por
   defecto tarda uno o dos minutos.
3. Entrar en DFU **sin volver a correr el banco**: mantener **BOOT0**, pulsar y soltar
   **NRST**, soltar BOOT0. (Un NRST sin BOOT0 vuelve a correr el banco y borra el log.)
4. `make read-log`: muestra el log en la terminal y guarda los CSV en `logs/<fecha>/`.
5. Pulsar NRST para salir de DFU (vuelve a correr el banco).

El log se borra en cada arranque (tarda 1–2 s, antes del primer mensaje). Ocupa unos 8 KB;
con `TRACE=1` puede pasar de 128 KB y se corta: usar `RUNS=1`. Si `make read-log` no muestra
nada, el log quedó vacío (todo 0xFF en `build/log.bin`): el firmware no llegó a escribir.

## El mismo banco en la PC

```sh
make host && ./build/host/stm32test
./build/host/stm32test | python3 tools/capture.py - --plot
```

Mismo código (simulador, software de vuelo y librería), con los tiempos medidos con el reloj
de la PC. Sirve para comparar: los resultados numéricos tienen que ser casi iguales a los de
la placa (las diferencias vienen de `libm`), y los tiempos dan la relación de velocidad.
Como la PC calcula mucho más rápido, ahí el tiempo de cálculo casi no afecta al vuelo.

Resultado en la PC (`PG_N=21`, `RUNS=3`): plan en frío de 20 iteraciones SCP que aterriza
en (0.00, 0.00) con rumbo −91° y ε = 0, y distancia media al blanco de 1.9–4.9 m en los tres
escenarios con viento, 8.4 m sin viento y 12.8 m con cizalladura y ráfagas.

## Qué no modela

Dinámica del canopy más allá del retardo del giro, viento vertical, pérdida de GPS,
latencia del GPS ni errores de la altura de referencia. El simulador sirve para medir la
guía en la placa y comparar configuraciones, no para predecir la precisión real.
