# Host build. The firmware sources are plain C99 with no platform dependency,
# so the SAME code that runs on the bike compiles and is tested here.
CC      ?= cc
CFLAGS  ?= -std=c99 -Wall -Wextra -Wno-unused-parameter -O2 -g -Iinclude
LDFLAGS ?= -lm

SRC  := $(wildcard src/*.c) $(wildcard src/edge/*.c) $(wildcard src/platform/*.c)
TEST := $(wildcard test/*.c)

.PHONY: test clean size sign scale
test: build/ktest
	@./build/ktest

build/ktest: $(SRC) $(TEST) | build
	$(CC) $(CFLAGS) -Itest $(SRC) $(TEST) -o $@ $(LDFLAGS)


# Rough flash/RAM footprint of the edge engine, for the MCU budget.
size: $(SRC) | build
	@$(CC) $(CFLAGS) -c $(SRC) -o /dev/null 2>/dev/null || true
	@for f in $(SRC); do o=build/$$(basename $$f .c).o; $(CC) $(CFLAGS) -c $$f -o $$o; done
	@size build/*.o | tail -n +1

build:
	@mkdir -p build

clean:
	@rm -rf build

sign: build/tlm-sign
build/tlm-sign: $(SRC) ../tools/sign_batch.c | build
	$(CC) $(CFLAGS) $(SRC) ../tools/sign_batch.c -o $@ $(LDFLAGS)



scale: build/tlm-scale
build/tlm-scale: $(SRC) ../tools/scale_sim.c | build
	$(CC) $(CFLAGS) $(SRC) ../tools/scale_sim.c -o $@ $(LDFLAGS)
