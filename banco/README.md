# banco: banco de pruebas en la PC, STM32F411, ESP32 y RP2350

[← README](../README.md) · resultados en [docs/informe_pg_n.md](../docs/informe_pg_n.md)

Firmware que simula **vuelos completos dentro de la placa** y mide lo que importa para
volar:
- cuánto tarda cada parte de la guía (velocidad de cálculo);
- cuánto tarda en reaccionar (primer plan, re-planificaciones, ciclos de control perdidos);
- cuánta memoria usa;
- qué potencia de cálculo tiene la placa;
- dónde aterriza (precisión).

No necesita sensores ni servos: solo la placa y el USB. El mismo código corre en las cuatro
plataformas. Lo único que cambia es `ports/<plataforma>/`.

| Plataforma | CPU | Toolchain | Graba | Salida |
|---|---|---|---|---|
| `pc` | x86-64 | `cc` | — | stdout |
| `stm32f411` | Cortex-M4F @ 100 MHz, 128 KB | `arm-none-eabi-gcc`, bare-metal | DFU (BOOT0 + NRST) | log en flash (por DFU) o UART en PA9 |
| `esp32` | Xtensa LX6 @ 240 MHz, 520 KB | ESP-IDF v6.1 | `idf.py flash` | UART0 (USB de la DevKit) |
| `rp2350` | Cortex-M33F @ 150 MHz, 520 KB | pico-sdk 2.3 | copiar el `.uf2` en BOOTSEL | USB CDC |

## Correr todo en una placa

```sh
tools/run_board.sh stm32f411            # Black Pill por DFU: pide los botones en cada N
tools/run_board.sh esp32 /dev/ttyUSB0   # automático (o el puerto que aparezca, p. ej. /dev/ttyACM0)
tools/run_board.sh rp2350 /dev/ttyACM0  # automático (la primera vez, BOOTSEL a mano)
tools/run_board.sh pc
```

Para cada `PG_N` (por defecto `NS="6 11 16 21 26 31"`), el script compila, graba, captura la
salida y la guarda en `docs/informe/datos/<plataforma>/N<n>/`: `log.txt`, los CSV y `size.txt` con
el tamaño del firmware. `PG_N` se fija al compilar, así que es un firmware por N.

- **Corridas:** `RUNS=10` por defecto. Con `RUNS=5` tarda la mitad.
- **Python:** las placas necesitan `pyserial`. El Python del ESP-IDF ya lo trae:
  `PY=~/.espressif/tools/python/v6.1/venv/bin/python tools/run_board.sh ...`. Si el puerto no
  abre, hay que estar en el grupo `uucp` (Arch) o `dialout` (Debian).
- **N que no entran en la RAM:** si la guía no entra (N grandes en el F411), el banco lo
  informa (`SETUP,ERROR_SETUP`) y sigue con el próximo N. Eso también es un resultado.
- **Duración:** el F411 es ~300 veces más lento que la PC. Con N=21, un plan en frío tarda
  ~5 s y cada N lleva varios minutos.

Después, `python3 docs/informe/make_report.py docs/informe/datos docs/informe/img` regenera los gráficos y
las tablas del [informe](../docs/informe_pg_n.md) con las placas que encuentre (la PC no entra en el
informe).

## Qué corre en la placa

| Parte | Archivo | Qué hace |
|---|---|---|
| Simulador ("planta") | `common/sim.c` | parafoil cinemático: velocidad y descenso según la densidad (Ec. 6) y el freno simétrico, giro con retardo de primer orden, viento con cizalladura y ráfagas, GPS con ruido |
| Software de vuelo | `common/flight.c` | el lazo del CanSat de [docs/guia.md](../docs/guia.md) 9.6: giro de 360° para estimar el viento, primer plan contra el viento, controlador a 20 Hz y `pg_replan` con cada fix |
| Potencia de cálculo | `common/cpu_bench.c` | microbenchmarks de las operaciones que usa QOCO |
| Banco | `common/main.c` | todas las pruebas, en el mismo orden en todas las plataformas |
| Plataforma | `ports/<plataforma>/` | reloj, salida, contador de ciclos, LED, pila y heap (ver `common/platform.h`) |

**El tiempo de cálculo cuenta en el vuelo.** Cuando la guía calcula (primer plan o
re-plan), el tiempo medido con el contador de ciclos se le descuenta al vuelo:
- el vehículo sigue volando con los frenos congelados;
- el controlador no corre;
- los fixes del GPS que llegan mientras tanto se pierden.

Es lo mismo que pasa en el vuelo real con `pg_replan` bloqueante. Así, la precisión medida en
cada placa ya incluye el efecto de su velocidad.

### Pruebas y líneas de salida

Las líneas con prefijo son CSV. `tools/capture.py` las separa en un archivo por prefijo; el
resto de la salida es para leer.

| Prueba | Prefijo → archivo | Qué mide |
|---|---|---|
| 0. Plataforma | `PLAT` → `plat.csv` | placa, CPU, MHz, SRAM, versión del compilador, PG_N, RUNS |
| 0. Potencia de cálculo | `CPU` → `cpu.csv` | float y double (mul+suma), división y raíz en float, int32, `memcpy`, lectura con índices desordenados (como los productos ralos) |
| 1. Memoria | `MEM` → `mem.csv` | `sizeof(pg_guidance)`, heap de QOCO, heap libre, pila máxima usada |
| 2. Planes en frío | `ITER`, `TRAJ`, `COLD` → `iters.csv`, `traj.csv`, `cold.csv` | dos escenarios: `cansat` (guía 9.2) y `paper` (el del notebook de la referencia). Tiempo y costo de cada iteración SCP, trayectoria, y la mediana de 5 planes (20 en la PC) |
| 3. Vuelos simulados | `RUN`, `SUM` → `runs.csv`, `summary.csv` | `RUNS` vuelos por escenario, con ruido distinto (ver abajo) |

Escenarios de vuelo (`SCENARIOS[]` en `common/main.c`):

| Escenario | Liberación | Viento | Extra |
|---|---|---|---|
| `40N_60E_w4E` | 40 m N, 60 m E | 4 m/s al Este | |
| `200N_150W_w4.7` | 200 m N, 150 m O | 4.7 m/s | |
| `300S_250W_w4` | 300 m S, 250 m O | 4 m/s | |
| `sobre_blanco_sin_viento` | sobre el blanco | 0 | |
| `cizalladura_rafagas` | 40 m N, 60 m E | 4 m/s, 40 % menos en el suelo | ráfagas de 0.8 m/s, giro más lento (τ = 1 s) |

Todos los escenarios comparten:
- 500 m de altura;
- airspeed de 8 m/s y descenso de 5 m/s;
- giro máximo de 0.3 rad/s;
- GPS a 1 Hz, con ±1 m de error en posición y ±0.3 m/s en velocidad.

Las columnas de `runs.csv`:

| Columna | Qué es |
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

## STM32F411 (Black Pill o Nucleo)

Bare-metal, sin HAL ni CubeMX. El reloj sale del HSI interno (16 MHz → PLL → 100 MHz), así
que no importa el cristal. Se arma con este `Makefile`:

```sh
make PG_N=16 RUNS=10       # build/arm/banco.elf, .bin y .hex
make flash                 # Black Pill por USB DFU (dfu-util)
make flash FLASHER=stlink  # con ST-Link y st-flash
make flash FLASHER=openocd # con ST-Link y OpenOCD (Nucleo o Black Pill por SWD)
make read-log              # lee por DFU el log que quedó en la flash
make BOARD=nucleo          # LED en PA5 en vez de PC13
```

DFU en la Black Pill: con el USB conectado, mantener **BOOT0**, pulsar y soltar **NRST** y
soltar BOOT0.

- **Salida serie:** 115200 8N1 por USART1 (**PA9**) y USART2 (**PA2**, el ST-Link de la
  Nucleo) a la vez.
- **Log en flash:** todo se graba también en el **último sector de la flash** (sector 7,
  0x08060000, 128 KB), así no hace falta un adaptador serie.
  - Al terminar, el LED parpadea lento (OK) o rápido (falla).
  - Para leerlo: poner la placa en DFU **sin** pulsar NRST solo (eso vuelve a correr el banco
    y borra el log) y `make read-log`.
- **Memoria:** el heap va del final de `.bss` a la pila, que tiene 8 KB y arranca pintada para
  medir cuánto se usó. Con 128 KB de RAM, N=31 no entra.

## ESP32 (DevKit, ESP32 clásico)

Proyecto ESP-IDF en `ports/esp32/`. La librería, QOCO y el banco se compilan en el componente
`main`. `sdkconfig.defaults` configura:
- 240 MHz y `-O2`;
- el **watchdog de tareas apagado**, porque un plan largo ocupa la CPU varios segundos;
- 16 KB de pila para la tarea main.

```sh
. ~/.espressif/tools/activate_idf_v6.1.sh
cd ports/esp32
idf.py -B build/N16 -DPG_N=16 -DRUNS=10 -DSDKCONFIG=build/N16/sdkconfig -p /dev/ttyUSB0 build flash
python3 ../../tools/capture.py /dev/ttyUSB0 --reset
```

`--reset` reinicia la placa por RTS al abrir el puerto, para leer desde el arranque. El LED
es el GPIO2, el de la mayoría de las DevKit.

También se puede grabar desde VS Code (extensión ESP-IDF) abriendo `ports/esp32`. Sin
`-DPG_N`, el N y las corridas salen de `set(PG_N 21)` y `set(RUNS 3)` en
`main/CMakeLists.txt`. En ese caso, cerrar el Monitor antes de capturar, porque ocupa el
puerto.

Sin placa, se puede probar en QEMU (`idf_tools.py install qemu-xtensa`). Sirve para ver que
anda, pero los tiempos no valen.

## RP2350 (Pico 2, núcleo ARM)

Proyecto pico-sdk en `ports/rp2350/`, que necesita `PICO_SDK_PATH`.

```sh
cd ports/rp2350
cmake -B build/N16 -G Ninja -DPG_N=16 -DRUNS=10 && ninja -C build/N16
cp build/N16/banco.uf2 /run/media/$USER/RP2350/   # con la placa en BOOTSEL
python3 ../../tools/capture.py /dev/ttyACM0 --start
```

- **Grabar:**
  - La primera vez, mantener BOOTSEL al conectar.
  - Después, `run_board.sh` la pone sola en BOOTSEL: el firmware del pico-sdk se reinicia ahí
    si se abre el puerto a 1200 baudios.
  - El `picotool` que baja el SDK puede venir sin soporte USB, así que no se usa.
  - Si el escritorio no monta la unidad RP2350 solo, montarla a mano. `RP2_MNT` indica dónde.
- **Salida:** por USB CDC. El banco espera, con el LED parpadeando, a que se abra el puerto
  **y** llegue un byte (`capture.py --start`). Algunos servicios del sistema abren el puerto un
  instante al conectar la placa, y sin el byte se perdería el comienzo.
- **Pila:** la de fábrica es de 2 KB. Se agranda a 16 KB al final de la RAM
  (`pico_set_linker_script_var` en `CMakeLists.txt`).

## En la PC

```sh
make host PG_N=16 RUNS=10 && ./build/host/banco | python3 tools/capture.py -
```

Es el mismo código, con los tiempos medidos con el reloj de la PC. Sirve como referencia:
- los resultados numéricos tienen que ser casi iguales a los de las placas, salvo diferencias
  de `libm` y de `float`;
- los tiempos dan la relación de velocidad.

## Qué no modela

- Dinámica del canopy más allá del retardo del giro.
- Viento vertical.
- Pérdida de GPS y latencia del GPS.
- Errores de la altura de referencia.

El simulador sirve para medir la guía en cada placa y comparar configuraciones, no para
predecir la precisión real.
