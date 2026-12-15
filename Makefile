# Static library in build/.  make  /  make -j  /  make PG_N=21  /  make examples  /  make clean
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
EXAMPLES  := $(patsubst %.c,$(BUILD)/%,$(wildcard examples/*.c))

INC      := -Iinclude
# -isystem silences warnings from the third-party headers in our files.
QOCO_INC := -isystem $(QOCO)/include -isystem $(QOCO)/algebra \
            -isystem $(QOCO)/algebra/builtin -isystem $(QOCO)/lib/qdldl/include \
            -isystem $(QOCO)/lib/amd

all: $(LIB)

examples: $(EXAMPLES)

# Rebuilt from scratch so that objects of deleted sources do not stay in the .a.
$(LIB): $(PG_OBJ) $(QOCO_OBJ) $(OBJ_LIST)
	@rm -f $@
	$(AR) rcs $@ $(PG_OBJ) $(QOCO_OBJ)

# These two files are rewritten only when their content changes: a new PG_N
# recompiles our objects, and adding or deleting a .c relinks the library.
$(DEFS_FILE): FORCE
	@mkdir -p $(BUILD)
	@echo "$(DEFS)" | cmp -s - $@ || echo "$(DEFS)" > $@

$(OBJ_LIST): FORCE
	@mkdir -p $(BUILD)
	@echo "$(PG_OBJ) $(QOCO_OBJ)" | cmp -s - $@ || echo "$(PG_OBJ) $(QOCO_OBJ)" > $@
FORCE:

$(BUILD)/src/%.o: src/%.c $(DEFS_FILE)
	@mkdir -p $(dir $@)
	$(CC) $(STD) $(CFLAGS) $(DEFS) $(WARN) $(INC) $(QOCO_INC) -MMD -MP -c $< -o $@

# Third-party code: no warnings.
$(BUILD)/$(QOCO)/%.o: $(QOCO)/%.c
	@mkdir -p $(dir $@)
	$(CC) $(STD) $(CFLAGS) -w $(QOCO_INC) -MMD -MP -c $< -o $@

$(BUILD)/examples/%: examples/%.c $(LIB) $(DEFS_FILE)
	@mkdir -p $(dir $@)
	$(CC) $(STD) $(CFLAGS) $(DEFS) $(WARN) $(INC) -MMD -MP $< $(LIB) -lm -o $@

clean:
	rm -rf $(BUILD)

.PHONY: all examples clean FORCE

.DELETE_ON_ERROR:

-include $(PG_OBJ:.o=.d) $(QOCO_OBJ:.o=.d) $(EXAMPLES:=.d)
