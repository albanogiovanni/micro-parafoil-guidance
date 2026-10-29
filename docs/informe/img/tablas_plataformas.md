| | STM32F411 | ESP32 | RP2350 |
|---|---|---|---|
| placa | STM32F411 @ 100 MHz (Black Pill) | ESP32 DevKit | RP2350 (Pico 2) |
| CPU | Cortex-M4F | Xtensa LX6 | Cortex-M33F |
| reloj [MHz] | 100 | 240 | 150 |
| SRAM del chip [KB] | 128 | 520 | 520 |
| compilador (GCC) | 16.2.0 | 15.2.0 | 16.2.0 |

Potencia de cálculo (valor medido):

| | STM32F411 | ESP32 | RP2350 |
|---|---|---|---|
| float mul+suma | 32 MFLOPS | 80 MFLOPS | 49 MFLOPS |
| double mul+suma | 1.3 MFLOPS | 3 MFLOPS | 5.7 MFLOPS |
| float división | 140 ns/op | 203.23 ns/op | 93.33 ns/op |
| float raíz | 190 ns/op | 282.44 ns/op | 103.33 ns/op |
| int32 mul+suma | 133.3 MOPS | 239.9 MOPS | 200 MOPS |
| memcpy | 16.6 MB/s | 377 MB/s | 256.5 MB/s |
| lectura dispersa | 67.55 ns/elem | 22.98 ns/elem | 33.36 ns/elem |
| float mul+suma por ciclo de reloj | 0.32 | 0.33 | 0.33 |

Veces más lenta que la placa más rápida en esa prueba:

| | STM32F411 | ESP32 | RP2350 |
|---|---|---|---|
| float mul+suma | 2.5× | 1.0× | 1.6× |
| double mul+suma | 4.4× | 1.9× | 1.0× |
| float división | 1.5× | 2.2× | 1.0× |
| float raíz | 1.8× | 2.7× | 1.0× |
| int32 mul+suma | 1.8× | 1.0× | 1.2× |
| memcpy | 22.7× | 1.0× | 1.5× |
| lectura dispersa | 2.9× | 1.0× | 1.5× |
| la guía: 1 iteración SCP | 2.5× | 1.0× | 1.2× |

RAM que usa la guía [KB] (✗ = no entró):

| placa | PG_N=6 | PG_N=11 | PG_N=16 | PG_N=21 | PG_N=26 | PG_N=31 |
|---|---|---|---|---|---|---|
| STM32F411 | 20 | 38 | 56 | 73 | 91 | 109 |
| ESP32 | 20 | 38 | 56 | 73 | 91 | 109 |
| RP2350 | 20 | 38 | 56 | 73 | 91 | 109 |

Heap libre después de iniciar la guía [KB]:

| placa | PG_N=6 | PG_N=11 | PG_N=16 | PG_N=21 | PG_N=26 | PG_N=31 |
|---|---|---|---|---|---|---|
| STM32F411 | 95 | 77 | 59 | 40 | 22 | 4 |
| ESP32 | 261 | 243 | 224 | 206 | 188 | 169 |
| RP2350 | 463 | 445 | 427 | 408 | 390 | 372 |

Plan completo, escenario del paper [ms] (* = QOCO falló a mitad del plan):

| placa | PG_N=6 | PG_N=11 | PG_N=16 | PG_N=21 | PG_N=26 | PG_N=31 |
|---|---|---|---|---|---|---|
| STM32F411 | 2636 | 5969 | 7965 | 11124 | 13277 | 16651 |
| ESP32 | 1126 | 2479 | 3254 | 4177 | 5282 | 6300 |
| RP2350 | 1305 | 2923 | 3873 | 4049* | 6096 | 7463 |

Una iteración SCP, escenario del paper [ms] (* = QOCO falló a mitad del plan):

| placa | PG_N=6 | PG_N=11 | PG_N=16 | PG_N=21 | PG_N=26 | PG_N=31 |
|---|---|---|---|---|---|---|
| STM32F411 | 64.29 | 127.01 | 215.26 | 308.99 | 442.57 | 555.04 |
| ESP32 | 28.15 | 51.64 | 85.63 | 122.85 | 160.07 | 210.01 |
| RP2350 | 32.63 | 62.19 | 104.67 | 192.82* | 210.19 | 257.35 |

Peor re-plan en vuelo [ms]:

| placa | PG_N=6 | PG_N=11 | PG_N=16 | PG_N=21 | PG_N=26 | PG_N=31 |
|---|---|---|---|---|---|---|
| STM32F411 | 722 | 1402 | 2007 | 2734 | 3816 | 5140 |
| ESP32 | 279 | 476 | 715 | 1122 | 1295 | 1485 |
| RP2350 | 333 | 532 | 826 | 1103 | 1256 | 1931 |

Distancia media al blanco, vuelos simulados [m]:

| placa | PG_N=6 | PG_N=11 | PG_N=16 | PG_N=21 | PG_N=26 | PG_N=31 |
|---|---|---|---|---|---|---|
| STM32F411 | 5.9 | 4.8 | 5.0 | 6.7 | 17.0 | 30.6 |
| ESP32 | 5.0 | 5.1 | 5.6 | 5.6 | 4.8 | 4.9 |
| RP2350 | 5.0 | 4.8 | 5.6 | 5.1 | 4.6 | 5.5 |

Tiempo con los frenos congelados por vuelo [s]:

| placa | PG_N=6 | PG_N=11 | PG_N=16 | PG_N=21 | PG_N=26 | PG_N=31 |
|---|---|---|---|---|---|---|
| STM32F411 | 2.6 | 5.4 | 8.7 | 11.9 | 19.8 | 28.3 |
| ESP32 | 1.1 | 2.0 | 3.2 | 4.3 | 5.8 | 7.1 |
| RP2350 | 1.2 | 2.3 | 3.8 | 5.2 | 6.9 | 8.7 |

Ciclos de control perdidos por vuelo (media):

| placa | PG_N=6 | PG_N=11 | PG_N=16 | PG_N=21 | PG_N=26 | PG_N=31 |
|---|---|---|---|---|---|---|
| STM32F411 | 49 | 103 | 171 | 234 | 391 | 559 |
| ESP32 | 18 | 37 | 61 | 83 | 113 | 139 |
| RP2350 | 21 | 43 | 73 | 99 | 134 | 171 |

Re-plans rechazados por ε ≥ 1 m/s:

| placa | PG_N=6 | PG_N=11 | PG_N=16 | PG_N=21 | PG_N=26 | PG_N=31 |
|---|---|---|---|---|---|---|
| STM32F411 | 4 de 312 | 1 de 343 | 1 de 348 | 3 de 353 | 172 de 494 | 235 de 552 |
| ESP32 | 0 de 301 | 0 de 301 | 0 de 310 | 5 de 327 | 2 de 342 | 0 de 341 |
| RP2350 | 0 de 301 | 0 de 303 | 0 de 314 | 3 de 336 | 0 de 341 | 0 de 351 |

Re-plans con falla del solver:

| placa | PG_N=6 | PG_N=11 | PG_N=16 | PG_N=21 | PG_N=26 | PG_N=31 |
|---|---|---|---|---|---|---|
| STM32F411 | 0 de 312 | 0 de 343 | 2 de 348 | 6 de 353 | 12 de 494 | 28 de 552 |
| ESP32 | 0 de 301 | 0 de 301 | 0 de 310 | 0 de 327 | 0 de 342 | 1 de 341 |
| RP2350 | 0 de 301 | 0 de 303 | 0 de 314 | 1 de 336 | 0 de 341 | 2 de 351 |

Pila máxima usada [B]:

| placa | PG_N=6 | PG_N=11 | PG_N=16 | PG_N=21 | PG_N=26 | PG_N=31 |
|---|---|---|---|---|---|---|
| STM32F411 | 2448 | 2448 | 2448 | 2408 | 2596 | 2836 |
| ESP32 | 2000 | 1992 | 2032 | 2264 | 2448 | 2696 |
| RP2350 | 2368 | 2344 | 2304 | 2356 | 2580 | 2820 |
