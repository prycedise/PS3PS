# Builds the PS3 solver. Run it through build.sh, which finds the toolchain.
#   build/ps3ps.self   for ps3load or a file manager
#   build/ps3ps.pkg    to install from the XMB

ifeq ($(strip $(PSL1GHT)),)
$(error Set PS3DEV and PSL1GHT to the toolchain directory, or run ./build.sh)
endif

TITLE       := PS3PS solver
APPID       := PS3PS0001
CONTENTID   := UP0001-$(APPID)_00-0000000000000000
B           ?= build
BUILDDIR    := $(B)/package

.DEFAULT_GOAL := all
include $(PSL1GHT)/ppu_rules

OBJECTS     := $(addprefix $(B)/,main.o server.o spus.o gravity.o liquid.o bodies.o rigid.o screen.o spu_program.o)
HEADERS     := $(wildcard include/*.h)
CFLAGS      := -O2 -Wall -Wextra -Wno-unused-parameter -std=gnu11 -mcpu=cell $(MACHDEP) -Iinclude $(LIBPSL1GHT_INC)
LIBS        := -lrsx -lgcm_sys -lnetctl -lnet -lsysutil -lsysmodule -lrt -llv2 -lm

# The solvers look at the same memory as vectors, as numbers and as structs.
SPU_CFLAGS  := -O3 -fno-strict-aliasing -Wall -Wextra -std=gnu11 -Iinclude -I$(PSL1GHT)/spu/include
SPU_LDFLAGS := -L$(PSL1GHT)/spu/lib -lsputhread

.PHONY: all clean
all: $(B)/ps3ps.self $(B)/ps3ps.pkg

$(B)/ps3ps.elf: $(OBJECTS)
	$(CC) $^ $(MACHDEP) $(LIBPSL1GHT_LIB) $(LIBS) -o $@

# The integrator is a set of simple loops: let the compiler use AltiVec.
$(B)/gravity.o: CFLAGS += -O3 -maltivec -ffast-math

$(B)/%.o: source/%.c $(HEADERS) | $(B)
	$(CC) $(CFLAGS) -c $< -o $@

$(B)/spu_program.o: source/spu_program.S $(B)/spu.elf
	$(CC) $(MACHDEP) -mcpu=cell -I$(B) -Wa,-I$(B) -c $< -o $@

SPU_OBJECTS := $(addprefix $(B)/spu_,main.o gravity.o liquid.o bodies.o rigid.o)

# An SPU has 256 KB for the program, its data and its stack, so what is not a tight loop is kept small.
$(B)/spu_bodies.o: SPU_CFLAGS += -Os
$(B)/spu_rigid.o: SPU_CFLAGS += -O2

$(B)/spu_%.o: spu/%.c spu/solver.h spu/liquid.h $(wildcard include/*job.h) | $(B)
	$(PS3DEV)/spu/bin/spu-gcc $(SPU_CFLAGS) -c $< -o $@

$(B)/spu.elf: $(SPU_OBJECTS)
	$(PS3DEV)/spu/bin/spu-gcc $^ $(SPU_LDFLAGS) -o $@
	$(PS3DEV)/spu/bin/spu-size $@
	@size=$$($(PS3DEV)/spu/bin/spu-size $@ | awk 'NR == 2 { print $$4 }'); \
		if [ $$size -gt 251904 ]; then echo "The SPU program leaves less than 10 KB for the stack." >&2; rm $@; exit 1; fi

$(B):
	mkdir -p $@

clean:
	rm -rf $(B)
