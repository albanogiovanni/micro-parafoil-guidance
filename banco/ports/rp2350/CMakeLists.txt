# Banco de pruebas en la RP2350 (núcleo ARM Cortex-M33, Pico 2). Un build por PG_N:
#   cmake -B build/N21 -G Ninja -DPG_N=21 -DRUNS=10 && ninja -C build/N21
# (lo hace tools/run_board.sh rp2350). Necesita PICO_SDK_PATH.
cmake_minimum_required(VERSION 3.13)

set(PICO_PLATFORM rp2350-arm-s CACHE STRING "")
set(PICO_BOARD pico2 CACHE STRING "")
include(pico_sdk_import.cmake)
project(banco C CXX ASM)
pico_sdk_init()

set(PG_N 21 CACHE STRING "nodos de la guía")
set(RUNS 3 CACHE STRING "corridas por escenario")

set(BANCO ${CMAKE_CURRENT_LIST_DIR}/../..)
set(ROOT ${BANCO}/..)
file(GLOB PG_SRC ${ROOT}/src/*.c)
file(GLOB QOCO_SRC ${ROOT}/qoco/src/*.c ${ROOT}/qoco/algebra/builtin/*.c ${ROOT}/qoco/lib/amd/*.c)
list(APPEND QOCO_SRC ${ROOT}/qoco/lib/qdldl/src/qdldl.c)

add_executable(banco
    platform_rp2350.c
    ${BANCO}/common/main.c ${BANCO}/common/sim.c ${BANCO}/common/flight.c
    ${BANCO}/common/out.c ${BANCO}/common/cpu_bench.c ${BANCO}/common/qoco_iters.c
    ${PG_SRC} ${QOCO_SRC})
target_include_directories(banco PRIVATE
    ${BANCO}/common ${ROOT}/include
    ${ROOT}/qoco/include ${ROOT}/qoco/algebra ${ROOT}/qoco/algebra/builtin
    ${ROOT}/qoco/lib/qdldl/include ${ROOT}/qoco/lib/amd)
target_compile_definitions(banco PRIVATE PG_N=${PG_N} RUNS=${RUNS} TRACE=0
    PICO_STACK_SIZE=0x4000)
target_compile_options(banco PRIVATE -O2)
set_source_files_properties(${QOCO_SRC} PROPERTIES COMPILE_OPTIONS "-w")
set_source_files_properties(platform_rp2350.c ${BANCO}/common/main.c ${BANCO}/common/sim.c
    ${BANCO}/common/flight.c ${BANCO}/common/out.c ${BANCO}/common/cpu_bench.c
    PROPERTIES COMPILE_OPTIONS "-Wall;-Wextra;-Wshadow")

# La pila por defecto (2 KB en SCRATCH_Y, de 4 KB) es chica: se mueve a 16 KB
# al final de la RAM principal, que se achica de 512 a 496 KB.
pico_set_linker_script_var(banco RAM_LENGTH 496k)
pico_set_linker_script_var(banco SCRATCH_Y_ORIGIN 0x2007C000)
pico_set_linker_script_var(banco SCRATCH_Y_LENGTH 16k)

target_link_libraries(banco pico_stdlib)
pico_enable_stdio_usb(banco 1)
pico_enable_stdio_uart(banco 0)
pico_add_extra_outputs(banco)
