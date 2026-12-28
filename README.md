# Modbus RTU Embedded

**Developer: Zeraig Amine** · Version 1.0.0 · MIT License

A portable **Modbus RTU master + slave stack in pure C99** for
microcontrollers: STM32, ESP32, Arduino, AVR, or any target with a UART.
Zero dependencies, **no dynamic allocation, no globals, no OS calls** in
the core — all state lives in caller-owned structs, so several instances
can run side by side and the same code unit-tests on your PC.

## Features

- Function codes **01, 02, 03, 04, 05, 06, 0x0F, 0x10**
  (read/write coils, discrete inputs, holding and input registers)
- Slave register bank over caller-owned tables (any table may be absent)
- Exception responses: illegal function / address / value
- Broadcast writes applied silently, exactly as the spec requires
- Master request builders, response parsers, transaction matching
  (address + function), exception decoding
- `mb_master_transact()` with timeout and retries over a HAL transport
  abstraction (send / receive / millisecond tick callbacks)
- RTU timing helpers: `mb_t35_us()` / `mb_t15_us()` silent intervals
- Strict validation: frame length, CRC16, quantities, byte counts
- Builds warning-free with `-Wall -Wextra -Werror`; tests also run under
  AddressSanitizer + UndefinedBehaviorSanitizer; CI included

## Quick start (host)

```sh
make test            # 31 checks
make test-sanitize   # same, under ASan/UBSan
make example         # master <-> slave loopback demo
```

Real output of `make example` on the development host:

```
Modbus RTU host loopback (slave addr 1, t3.5@9600 = 4011 us)
TX read holding[0..3]: 01 03 00 00 00 04 44 09
RX response:           01 03 08 00 EB 01 E0 04 B0 00 3C 4E 18
temperature=23.5 C  humidity=48.0 %  pressure=1200 hPa  fan=60 %
TX write coil0=ON:     01 05 00 00 FF 00 8C 3A
RX echo:               01 05 00 00 FF 00 8C 3A
coil0 now ON
fan setpoint now 85 %
```

CMake works too: `cmake -B build && cmake --build build && ctest --test-dir build`.

## Slave in 20 lines

```c
#include "modbus_rtu.h"

static uint8_t  coils[16];
static uint16_t holding[16];
static mb_slave slave = { .address = 1,
                          .coils = coils,   .coil_count = 16,
                          .holding = holding, .holding_count = 16 };

/* Call from your UART frame-complete path (t3.5 gap or DMA idle). */
void on_rtu_frame(const uint8_t *frame, size_t len)
{
    uint8_t resp[MB_MAX_FRAME];
    size_t resp_len = 0;
    if (mb_slave_process(&slave, frame, len, resp, sizeof resp, &resp_len) == MB_OK
        && resp_len > 0) {
        uart_send(resp, resp_len);   /* your RS-485 transmit, DE/RE handled there */
    }
}
```

## Master in 15 lines

```c
uint8_t req[MB_MAX_FRAME], resp[MB_MAX_FRAME];
size_t n = mb_master_read(1, MB_FC_READ_HOLDING, 0, 4, req, sizeof req);
size_t rn = 0; uint8_t exception = 0;
mb_status st = mb_master_transact(&transport, req, n,
                                  resp, sizeof resp, &rn,
                                  200 /*timeout ms*/, 2 /*retries*/, &exception);
if (st == MB_OK) {
    uint16_t values[4], count;
    mb_master_parse_registers(resp, rn, values, 4, &count);
}
```

## Porting (integration sketches)

> The sketches below show the intended wiring. They are **documentation,
> not hardware-tested code** — the stack itself is host-tested; verify
> timing and transceiver control on your board.

### STM32 (HAL, USART + DMA idle-line)

```c
static int stm_send(void *ctx, const uint8_t *d, size_t n) {
    /* raise RS-485 DE, transmit, wait TC, drop DE */
    return HAL_UART_Transmit(&huart2, (uint8_t *)d, n, 100) == HAL_OK ? 0 : -1;
}
static uint32_t stm_tick(void *ctx) { return HAL_GetTick(); }
/* receive: collect bytes in the DMA circular buffer; a frame is complete
 * after mb_t35_us(baud) of silence (USART IDLE interrupt is a good fit). */
mb_transport transport = { stm_send, stm_receive, stm_tick, NULL };
```

### ESP32 (ESP-IDF UART driver)

```c
static int esp_send(void *ctx, const uint8_t *d, size_t n) {
    return uart_write_bytes(UART_NUM_1, d, n) == (int)n ? 0 : -1;
}
static int esp_receive(void *ctx, uint8_t *b, size_t cap, uint32_t timeout_ms) {
    return uart_read_bytes(UART_NUM_1, b, cap, pdMS_TO_TICKS(timeout_ms));
}
static uint32_t esp_tick(void *ctx) {
    return (uint32_t)(esp_timer_get_time() / 1000);
}
mb_transport transport = { esp_send, esp_receive, esp_tick, NULL };
/* Tip: uart_set_rx_timeout() gives you the t3.5-style frame gap. */
```

### Arduino / AVR

Use `Serial.write()` for send, a byte-collecting loop with
`micros()`-based t3.5 gap detection for receive, and `millis()` as tick.
The core needs only `<stdint.h>`, `<stddef.h>` and `<string.h>`.

## Layout

```
include/modbus_rtu.h     documented public API
src/modbus_rtu.c         the whole stack (~400 lines)
examples/host_loopback.c master<->slave demo, no hardware needed
tests/test_modbus_rtu.c  31 host checks, tiny built-in harness
Makefile / CMakeLists.txt / .github/workflows/ci.yml
```

## Limits (explicit)

- RTU only (no Modbus TCP/ASCII), single-frame transactions
- Coils/discrete stored one byte per bit (simple, slightly more RAM)
- No built-in UART driver: framing (t3.5 gap), RS-485 DE/RE control and
  baud setup belong to your board layer, via the callbacks above
- Host-tested only so far; no claim of on-hardware validation yet

## License

MIT — see [LICENSE](LICENSE). Developed by **Zeraig Amine**.
