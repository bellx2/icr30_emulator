# IC-R30 CPU emulator built on sim/rx from GDB 17.2
# GDB_SRC: the gdb-17.2 source tree, GDB_BUILD: the directory where all-sim was built with --target=rx-elf
ifeq ($(filter clean,$(MAKECMDGOALS)),)
ifeq ($(GDB_SRC),)
$(error GDB_SRC is not set)
endif
ifeq ($(GDB_BUILD),)
$(error GDB_BUILD is not set)
endif
endif

VERSION := $(shell cat VERSION)
SIMSRC = $(GDB_SRC)/sim/rx
SIMOBJ = $(GDB_BUILD)/sim/rx
CFLAGS = -g -O2 -DHAVE_CONFIG_H -DWITH_HW=1 -DDEFAULT_INLINE=0 \
	-Isrc -I$(SIMOBJ) -I$(GDB_BUILD)/sim -I$(GDB_SRC)/sim -I$(GDB_SRC)/include -I$(GDB_BUILD)/bfd \
	-I$(GDB_BUILD) -I$(SIMSRC) -I$(GDB_SRC)/sim/common \
	-Wno-deprecated-non-prototype -DRXEMU_VERSION='"$(VERSION)"'

# Unmodified upstream objects (mem.o / rx.o / main.o are replaced by ours)
SIM_OBJS = $(addprefix $(SIMOBJ)/,fpu.o load.o misc.o syscalls.o trace.o gdb-if.o err.o)
LIBS = $(GDB_BUILD)/bfd/.libs/libbfd.a $(GDB_BUILD)/opcodes/.libs/libopcodes.a \
	$(GDB_BUILD)/libiberty/libiberty.a $(GDB_BUILD)/gnulib/import/libgnu.a \
	$(GDB_BUILD)/sim/common/libcommon.a -lz -ltermcap

AMBE2 = third_party/ambe2-c/decoder
AMBE2_OBJS = $(patsubst %.c,%.o,$(filter-out $(AMBE2)/src/mbelib_compat.c,$(wildcard $(AMBE2)/src/*.c)))
C55_OBJS = src/c55/c55sim.o src/c55/r30dsp.o third_party/mbelib/dstar.o $(AMBE2_OBJS)
EMU_OBJS = $(addprefix src/,rxemu.o periph.o eeprom.o timers.o sci.o sdr.o keys.o afbus.o fast.o civ.o gps.o sdhi.o ssi.o faci.o)

rxemu: $(EMU_OBJS) build/mem.o build/rx.o build/reg.o $(C55_OBJS)
	$(CXX) -o $@ $^ $(SIM_OBJS) $(LIBS)

# AMBE+2 decoder for DCR / NXDN etc. (ambe2-c, third_party/ambe2-c/VENDORED.md)
$(AMBE2)/src/%.o: $(AMBE2)/src/%.c
	$(CC) -std=c99 -O2 -w -I$(AMBE2)/include -I$(AMBE2)/src -c -o $@ $<

# D-STAR voice decoder (mbelib, third_party/mbelib/VENDORED.md)
third_party/mbelib/dstar.o: third_party/mbelib/*.c third_party/mbelib/*.h
	$(CC) -std=gnu99 -O2 -w -c -o $@ third_party/mbelib/dstar.c

src/c55/%.o: src/c55/%.cpp src/c55/c55sim.h src/c55/r30dsp.h
	$(CXX) -std=c++17 -O2 -c -o $@ $<

src/sdr.o: src/sdr.cpp src/sdr.h
	$(CXX) -std=c++17 -O2 -c -o $@ $<

dsp_test: src/c55/dsp_test.cpp $(C55_OBJS)
	$(CXX) -std=c++17 -O2 -o $@ $^

# Generate the patched sim sources
build/%.c: $(SIMSRC)/%.c src/patches/%.c.patch
	mkdir -p build
	cp $< $@
	patch -s $@ src/patches/$*.c.patch

build/%.o: build/%.c src/periph.h
	$(CC) $(CFLAGS) -c -o $@ $<

src/%.o: src/%.c src/periph.h VERSION
	$(CC) $(CFLAGS) -c -o $@ $<

clean:
	rm -rf build rxemu dsp_test src/*.o src/c55/*.o third_party/mbelib/dstar.o $(AMBE2)/src/*.o

.PHONY: clean
