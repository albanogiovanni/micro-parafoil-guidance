# Banco de pruebas: simula vuelos completos y mide tiempos de cálculo, tiempos
# de reacción, memoria, potencia de cálculo y precisión del aterrizaje.
# Este Makefile arma la PC y el STM32F411; ESP32 y RP2350 tienen su proyecto
# en ports/ (ver README.md y tools/run_board.sh).
#
#   make host && ./build/host/banco        el banco en la PC
#   make                  firmware del STM32F411 (build/arm/banco.elf/.bin/.hex)
#   make flash            graba con FLASHER=dfu (por defecto), stlink u openocd
#   make read-log         lee por DFU el log que quedó en la flash (sin adaptador serie)
#   make BOARD=nucleo     LED en PA5 (Nucleo-F411RE); por defecto PC13 (Black Pill)
#   make PG_N=21 RUNS=3 TRACE=1
#   make clean

PG_N     ?= 21
RUNS     ?= 3
TRACE    ?= 0
BOARD    ?= blackpill
FLASHER  ?= dfu

ROOT     := ..
BUILD    := build
ARM_DIR  := $(BUILD)/arm
HOST_DIR := $(BUILD)/host

APP_DEFS := -DPG_N=$(PG_N) -DRUNS=$(RUNS) -DTRACE=$(TRACE)
APP_INC  := -Icommon -I$(ROOT)/include
# Solo para common/qoco_iters.c, que lee el resultado del solver.
QOCO_INC := $(addprefix -isystem $(ROOT)/qoco/,include algebra algebra/builtin lib/qdldl/include lib/amd)
APP_WARN := -Wall -Wextra -Wshadow
COMMON   := common/main.c common/sim.c common/flight.c common/out.c common/cpu_bench.c common/qoco_iters.c

# --- STM32F411 (Cortex-M4F, 100 MHz) ----------------------------------------
CROSS    := arm-none-eabi-
ARM_CC   := $(CROSS)gcc
ARM_AR   := $(CROSS)ar
OBJCOPY  := $(CROSS)objcopy
SIZE     := $(CROSS)size
MCU      := -mcpu=cortex-m4 -mthumb -mfloat-abi=hard -mfpu=fpv4-sp-d16
ARM_OPT  := -O2 -ffunction-sections -fdata-sections
ARM_LIB  := $(ARM_DIR)/pg/libparafoil_guidance.a
STM32    := ports/stm32f411
ARM_SRC  := $(COMMON) $(STM32)/platform_stm32.c $(STM32)/startup.c $(STM32)/syscalls.c
ARM_OBJ  := $(ARM_SRC:%.c=$(ARM_DIR)/%.o)
BOARD_DEF := $(if $(filter nucleo,$(BOARD)),-DBOARD_NUCLEO,-DBOARD_BLACKPILL)
LDSCRIPT := $(STM32)/stm32f411ce.ld
ELF      := $(ARM_DIR)/banco.elf

# --- PC ---------------------------------------------------------------------
HOST_CC  ?= cc
HOST_LIB := $(HOST_DIR)/pg/libparafoil_guidance.a
HOST_SRC := $(COMMON) ports/host/platform_host.c
HOST_OBJ := $(HOST_SRC:%.c=$(HOST_DIR)/%.o)
HOST_BIN := $(HOST_DIR)/banco

all: $(ELF) $(ELF:.elf=.bin) $(ELF:.elf=.hex)
	@$(SIZE) $(ELF)

# La librería se compila con el Makefile de la raíz, en un directorio propio
# y con los mismos PG_N y flags de FPU que el firmware.
$(ARM_LIB): FORCE
	@$(MAKE) --no-print-directory -C $(ROOT) BUILD=banco/$(ARM_DIR)/pg \
	    CC=$(ARM_CC) AR=$(ARM_AR) PG_N=$(PG_N) CFLAGS="$(ARM_OPT) $(MCU)"

$(HOST_LIB): FORCE
	@$(MAKE) --no-print-directory -C $(ROOT) BUILD=banco/$(HOST_DIR)/pg \
	    CC=$(HOST_CC) PG_N=$(PG_N) CFLAGS="-O2"

$(ARM_DIR)/%.o: %.c $(ARM_DIR)/defs
	@mkdir -p $(dir $@)
	$(ARM_CC) -std=gnu11 $(ARM_OPT) $(MCU) $(APP_WARN) $(APP_DEFS) $(BOARD_DEF) $(APP_INC) $(QOCO_INC) -MMD -MP -c $< -o $@

$(ELF): $(ARM_OBJ) $(ARM_LIB) $(LDSCRIPT)
	$(ARM_CC) $(MCU) -T$(LDSCRIPT) -nostartfiles --specs=nano.specs -u _printf_float \
	    -Wl,--gc-sections -Wl,-Map=$(ARM_DIR)/banco.map -Wl,--print-memory-usage \
	    $(ARM_OBJ) $(ARM_LIB) -lm -o $@

%.bin: %.elf
	$(OBJCOPY) -O binary $< $@

%.hex: %.elf
	$(OBJCOPY) -O ihex $< $@

host: $(HOST_BIN)

# En la PC el plan en frío se repite 20 veces (en las placas, 5).
$(HOST_DIR)/%.o: %.c $(HOST_DIR)/defs
	@mkdir -p $(dir $@)
	$(HOST_CC) -std=gnu11 -O2 $(APP_WARN) $(APP_DEFS) -DCOLD_REPEAT=20 $(APP_INC) $(QOCO_INC) -MMD -MP -c $< -o $@

$(HOST_BIN): $(HOST_OBJ) $(HOST_LIB)
	$(HOST_CC) $(HOST_OBJ) $(HOST_LIB) -lm -o $@

# Cambiar PG_N, RUNS, TRACE o BOARD recompila los objetos.
$(ARM_DIR)/defs $(HOST_DIR)/defs: FORCE
	@mkdir -p $(dir $@)
	@echo "$(APP_DEFS) $(BOARD_DEF)" | cmp -s - $@ || echo "$(APP_DEFS) $(BOARD_DEF)" > $@

# --- Grabar -----------------------------------------------------------------
# dfu:     Black Pill por USB. Mantener BOOT0, pulsar NRST, soltar BOOT0.
# stlink:  st-flash (stlink-tools) con un ST-Link.
# openocd: OpenOCD con un ST-Link (Nucleo o Black Pill por SWD).
flash: flash-$(FLASHER)

flash-dfu: all
	dfu-util -a 0 -s 0x08000000:leave -D $(ELF:.elf=.bin)

flash-stlink: all
	st-flash --reset write $(ELF:.elf=.bin) 0x08000000

flash-openocd: all
	openocd -f interface/stlink.cfg -f target/stm32f4x.cfg \
	    -c "program $(ELF) verify reset exit"

# El log está en el sector 7 de la flash (ver el linker script). Entrar en DFU
# con BOOT0 + NRST: un NRST solo vuelve a correr el banco y borra el log.
# LOG_OUT: dónde guardar los CSV (por defecto logs/<fecha>/).
LOG_ADDR := 0x08060000
LOG_SIZE := 131072
LOG_OUT  ?=

read-log:
	@mkdir -p $(BUILD)
	rm -f $(BUILD)/log.bin
	dfu-util -a 0 -s $(LOG_ADDR):$(LOG_SIZE) -U $(BUILD)/log.bin
	tr -d '\377' < $(BUILD)/log.bin > $(BUILD)/log.txt
	python3 tools/capture.py - $(if $(LOG_OUT),--out $(LOG_OUT)) < $(BUILD)/log.txt

clean:
	rm -rf $(BUILD)

FORCE:
.PHONY: all host flash flash-dfu flash-stlink flash-openocd read-log clean FORCE
.DELETE_ON_ERROR:

-include $(ARM_OBJ:.o=.d) $(HOST_OBJ:.o=.d)
