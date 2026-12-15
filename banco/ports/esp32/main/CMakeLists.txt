# El banco (common/), la librería (src/) y QOCO se compilan dentro de este
# componente, con las mismas fuentes que usan la PC y el STM32.
set(BANCO ${CMAKE_CURRENT_LIST_DIR}/../../..)
set(ROOT ${BANCO}/..)

if(NOT DEFINED PG_N)
    set(PG_N 21)
endif()
if(NOT DEFINED RUNS)
    set(RUNS 3)
endif()

file(GLOB PG_SRC ${ROOT}/src/*.c)
file(GLOB QOCO_SRC ${ROOT}/qoco/src/*.c ${ROOT}/qoco/algebra/builtin/*.c ${ROOT}/qoco/lib/amd/*.c)
list(APPEND QOCO_SRC ${ROOT}/qoco/lib/qdldl/src/qdldl.c)

idf_component_register(
    SRCS platform_esp32.c
         ${BANCO}/common/main.c ${BANCO}/common/sim.c ${BANCO}/common/flight.c
         ${BANCO}/common/out.c ${BANCO}/common/cpu_bench.c ${BANCO}/common/qoco_iters.c
         ${PG_SRC} ${QOCO_SRC}
    INCLUDE_DIRS ${BANCO}/common ${ROOT}/include
    PRIV_INCLUDE_DIRS ${ROOT}/qoco/include ${ROOT}/qoco/algebra ${ROOT}/qoco/algebra/builtin
                      ${ROOT}/qoco/lib/qdldl/include ${ROOT}/qoco/lib/amd
    PRIV_REQUIRES esp_driver_gpio esp_hw_support freertos heap)

target_compile_definitions(${COMPONENT_LIB} PRIVATE PG_N=${PG_N} RUNS=${RUNS} TRACE=0)
# QOCO y compañía: código de terceros, sin warnings (igual que el Makefile de la raíz).
set_source_files_properties(${QOCO_SRC} PROPERTIES COMPILE_OPTIONS "-w")
