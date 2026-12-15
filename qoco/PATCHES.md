# Changes to QOCO

Copy of [QOCO](https://github.com/qoco-org/qoco) **v0.3.2** (BSD-3-Clause, see `LICENSE`) with its
dependencies:

- `lib/qdldl`: QDLDL 0.1.7, modified by QOCO (Apache-2.0, see `lib/qdldl/LICENSE`).
- `lib/amd`: AMD from SuiteSparse (BSD-3-Clause, license in the header of each file).

Only the files needed by the `builtin` CPU backend are included. The algorithm is unchanged.

| File | Change | Reason |
|---|---|---|
| `include/qoco_config.h` | Written by hand (upstream generates it with CMake): version, `QOCO_SINGLE_PRECISION`, `QOCO_CUSTOM_ALLOCATOR`, no OS macros | Same build on PC and microcontrollers, without CMake |
| `lib/qdldl/include/qdldl_types.h`, `qdldl_version.h` | Written by hand: `int` indices, `float` values | Same as above |
| `include/definitions.h` | With `QOCO_CUSTOM_ALLOCATOR`, `qoco_malloc/calloc/free` call `qoco_custom_malloc/calloc/free` | Measure peak memory (implemented in `src/heap.c` of this project) |
| `src/common_linalg.c`, `src/qoco_utils.c`, `algebra/builtin/builtin_linalg.c`, `algebra/builtin/qdldl_backend.c` | Direct calls to `malloc`/`calloc`/`free` replaced by `qoco_malloc`/`qoco_calloc`/`qoco_free` | Upstream mixes both; now all memory goes through one place |
| `include/timer.h`, `src/timer_none.c` (new) | Without an OS macro, `QOCOTimer` is an empty struct and the timer does nothing | Microcontrollers have no `clock_gettime` |
| `lib/amd/SuiteSparse_config.h` | Defines `NTIMER` | Same as above, for AMD |
| `src/qoco_api.c` (`qoco_solve`) | Each solve resets the best iterate (`best_valid`, `best_metric`, `best_iter`) and `ir_iters` | Fixes a v0.3.2 bug: after a data update, a solve ending in a numerical error could return the best iterate of a previous problem |
| `algebra/builtin/qdldl_backend.c` (`amd_order`) | Casts to `int32_t*` and a size `_Static_assert` | On Xtensa (ESP32) `int32_t` is `long`, and GCC 15 rejects the pointer types |

One v0.3.2 behavior is handled outside these files: when it stalls, QOCO multiplies
`settings->kkt_dynamic_reg` by 10 and keeps the change for later solves. `src/guidance.c` restores
the settings with `qoco_update_settings()` before every solve.
