# Librería estática en build/.  make  /  make -j  /  make PG_N=21  /  make clean
CC       ?= cc
AR       ?= ar
CFLAGS   ?= -O2

STD      := -std=c99
WARN     := -Wall -Wextra -Wpedantic -Wshadow -Wdouble-promotion -Wfloat-conversion
DEFS     := $(if $(PG_N),-DPG_N=$(PG_N)) $(if $(PG_MAX_ITER),-DPG_MAX_ITER=$(PG_MAX_ITER))

BUILD     := build
QOCO      := qoco
LIB       := $(BUILD)/libparafoil_guidance.a
DEFS_FILE := $(BUILD)/defs
OBJ_LIST  := $(BUILD)/objs

PG_SRC    := $(wildcard src/*.c)
QOCO_SRC  := $(wildcard $(QOCO)/src/*.c) $(wildcard $(QOCO)/algebra/builtin/*.c) \
             $(QOCO)/lib/qdldl/src/qdldl.c $(wildcard $(QOCO)/lib/amd/*.c)

PG_OBJ    := $(PG_SRC:%.c=$(BUILD)/%.o)
QOCO_OBJ  := $(QOCO_SRC:%.c=$(BUILD)/%.o)

INC      := -Iinclude
# -isystem: los headers de QOCO son de terceros y no queremos sus warnings en
# nuestros archivos (con -I, clang avisa de structs.h).
QOCO_INC := -isystem $(QOCO)/include -isystem $(QOCO)/algebra \
            -isystem $(QOCO)/algebra/builtin -isystem $(QOCO)/lib/qdldl/include \
            -isystem $(QOCO)/lib/amd

all: $(LIB)

# Se rearma desde cero: si se borró un fuente, su objeto no queda en el .a.
$(LIB): $(PG_OBJ) $(QOCO_OBJ) $(OBJ_LIST)
	@rm -f $@
	$(AR) rcs $@ $(PG_OBJ) $(QOCO_OBJ)

# Estos dos archivos se reescriben solo cuando cambia su contenido, y fuerzan
# lo que depende de ellos: cambiar PG_N recompila nuestros objetos, agregar o
# borrar un .c rearma la librería.
$(DEFS_FILE): FORCE
	@mkdir -p $(BUILD)
	@echo "$(DEFS)" | cmp -s - $@ || echo "$(DEFS)" > $@

$(OBJ_LIST): FORCE
	@mkdir -p $(BUILD)
	@echo "$(PG_OBJ) $(QOCO_OBJ)" | cmp -s - $@ || echo "$(PG_OBJ) $(QOCO_OBJ)" > $@
FORCE:

# Nuestros archivos: los mismos warnings con los que se desarrolló.
$(BUILD)/src/%.o: src/%.c $(DEFS_FILE)
	@mkdir -p $(dir $@)
	$(CC) $(STD) $(CFLAGS) $(DEFS) $(WARN) $(INC) $(QOCO_INC) -MMD -MP -c $< -o $@

# QOCO y compañía: código de terceros, sin warnings.
$(BUILD)/$(QOCO)/%.o: $(QOCO)/%.c
	@mkdir -p $(dir $@)
	$(CC) $(STD) $(CFLAGS) -w $(QOCO_INC) -MMD -MP -c $< -o $@

clean:
	rm -rf $(BUILD)

.PHONY: all clean FORCE

.DELETE_ON_ERROR:

-include $(PG_OBJ:.o=.d) $(QOCO_OBJ:.o=.d)
