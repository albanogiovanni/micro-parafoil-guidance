# QOCO incluido en parafoil_guidance

Copia de [QOCO](https://github.com/qoco-org/qoco) **v0.3.2** (BSD-3-Clause, ver `LICENSE`),
con sus dependencias:

- `lib/qdldl`: QDLDL 0.1.7 modificado por QOCO (Apache-2.0, ver `lib/qdldl/LICENSE`).
- `lib/amd`: AMD de SuiteSparse (BSD-3-Clause, la licencia está en la cabecera de cada archivo).

Solo se copió lo necesario para el backend `builtin` en CPU (sin CUDA, tests, benchmarks ni docs).

## Cambios respecto del original

| Archivo | Cambio | Motivo |
|---|---|---|
| `include/qoco_config.h` | Generado a mano (upstream lo genera CMake): versión, `QOCO_SINGLE_PRECISION`, `QOCO_CUSTOM_ALLOCATOR`, sin macros de SO | Compilar igual en PC y en MCUs sin el CMake de QOCO |
| `lib/qdldl/include/qdldl_types.h`, `qdldl_version.h` | Generados a mano: índices `int`, valores `float` | Ídem |
| `include/definitions.h` | Si `QOCO_CUSTOM_ALLOCATOR` está definido, `qoco_malloc/calloc/free` llaman a `qoco_custom_malloc/calloc/free` | Medir el pico de memoria (implementados en `src/heap.c` del proyecto) |
| `src/common_linalg.c`, `src/qoco_utils.c`, `algebra/builtin/builtin_linalg.c`, `algebra/builtin/qdldl_backend.c` | Las llamadas directas a `malloc`/`calloc`/`free` pasan a `qoco_malloc`/`qoco_calloc`/`qoco_free` | Upstream mezcla ambas; así toda la memoria pasa por el mismo lugar |
| `include/timer.h` + `src/timer_none.c` (nuevo) | Si no hay macro de SO, `QOCOTimer` es un struct vacío y el temporizador no hace nada | Los MCUs no tienen `clock_gettime`; el tiempo lo mide el benchmark |
| `lib/amd/SuiteSparse_config.h` | Define `NTIMER` | Ídem para AMD |
| `src/qoco_api.c` (`qoco_solve`) | Al empezar cada `solve` se olvida la "mejor iteración" del `solve` anterior (`best_valid`, `best_metric`, `best_iter`) y se pone en cero `ir_iters` | Corrige un bug de v0.3.2: si se actualizan los datos y el `solve` siguiente termina con error numérico, QOCO devolvía la mejor iteración de un problema anterior |
| `algebra/builtin/qdldl_backend.c` (`amd_order`) | Casts a `int32_t*` y un `_Static_assert` de tamaño | En Xtensa (ESP32) `int32_t` es `long`: GCC 15 da error de tipos de puntero incompatibles |

Fuera de estos archivos hay otro detalle de v0.3.2 que no requiere parche: cuando el método
se estanca, QOCO multiplica `settings->kkt_dynamic_reg` por 10 y el cambio queda para los
`solve` siguientes. `src/guidance.c` restaura los ajustes con `qoco_update_settings()` antes
de cada `solve`.

No se cambió nada del algoritmo.
