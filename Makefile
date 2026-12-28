CC      ?= gcc
CFLAGS  ?= -std=c99 -Wall -Wextra -Werror -O2 -Iinclude
SAN     := -fsanitize=address,undefined -g

all: test example

test: build/test_modbus_rtu
	./build/test_modbus_rtu

build/test_modbus_rtu: src/modbus_rtu.c tests/test_modbus_rtu.c include/modbus_rtu.h
	mkdir -p build
	$(CC) $(CFLAGS) src/modbus_rtu.c tests/test_modbus_rtu.c -o $@

test-sanitize:
	mkdir -p build
	$(CC) $(CFLAGS) $(SAN) src/modbus_rtu.c tests/test_modbus_rtu.c -o build/test_san
	./build/test_san

example: build/host_loopback
	./build/host_loopback

build/host_loopback: src/modbus_rtu.c examples/host_loopback.c include/modbus_rtu.h
	mkdir -p build
	$(CC) $(CFLAGS) src/modbus_rtu.c examples/host_loopback.c -o $@

clean:
	rm -rf build
.PHONY: all test test-sanitize example clean
