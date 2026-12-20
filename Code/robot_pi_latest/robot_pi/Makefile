CC      ?= gcc
CFLAGS  ?= -O2 -Wall -Wextra -std=gnu11
CPPFLAGS += -Isrc
LDLIBS  = -lm

LIB_SRC = src/params.c src/smc.c src/serial_port.c src/logger.c

all: robot_pi sim_closed_loop

robot_pi: src/main.c $(LIB_SRC) src/*.h src/protocol.h
	$(CC) $(CFLAGS) $(CPPFLAGS) -o $@ src/main.c $(LIB_SRC) $(LDLIBS)

sim_closed_loop: tests/sim_closed_loop.c src/params.c src/smc.c src/*.h
	$(CC) $(CFLAGS) $(CPPFLAGS) -o $@ tests/sim_closed_loop.c src/params.c src/smc.c $(LDLIBS)

test: sim_closed_loop
	./sim_closed_loop config/robot.conf

clean:
	rm -f robot_pi sim_closed_loop sim_nominal_delay.csv

.PHONY: all test clean
