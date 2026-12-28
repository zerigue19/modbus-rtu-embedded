/*
 * modbus_rtu.h - Portable Modbus RTU stack for microcontrollers
 *
 * Developer: Zeraig Amine
 * License: MIT
 *
 * Pure C99, zero dependencies, no dynamic allocation, no OS calls in the
 * core. All state lives in caller-owned context structs, so several slave
 * or master instances can run side by side (reentrant, no globals).
 *
 * Porting: the core works on byte buffers. Your UART/DMA/interrupt layer
 * only has to (a) hand complete RTU frames to mb_slave_process(), and
 * (b) transmit the response bytes it returns. For the master side, fill
 * an mb_transport with send/receive/tick callbacks (see README for STM32
 * HAL and ESP32 integration sketches).
 */
#ifndef MODBUS_RTU_H
#define MODBUS_RTU_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MB_MAX_FRAME        256u  /* Modbus RTU ADU limit */
#define MB_BROADCAST_ADDR   0u
#define MB_MAX_READ_BITS    2000u
#define MB_MAX_READ_REGS    125u
#define MB_MAX_WRITE_BITS   1968u
#define MB_MAX_WRITE_REGS   123u

/* Function codes implemented by the slave. */
#define MB_FC_READ_COILS        0x01u
#define MB_FC_READ_DISCRETE     0x02u
#define MB_FC_READ_HOLDING      0x03u
#define MB_FC_READ_INPUT        0x04u
#define MB_FC_WRITE_COIL        0x05u
#define MB_FC_WRITE_REGISTER    0x06u
#define MB_FC_WRITE_COILS       0x0Fu
#define MB_FC_WRITE_REGISTERS   0x10u

/* Modbus exception codes returned in exception responses. */
#define MB_EX_ILLEGAL_FUNCTION  0x01u
#define MB_EX_ILLEGAL_ADDRESS   0x02u
#define MB_EX_ILLEGAL_VALUE     0x03u

typedef enum {
    MB_OK = 0,
    MB_ERR_ARGUMENT,     /* NULL pointer or invalid argument */
    MB_ERR_LENGTH,       /* frame too short/long or truncated payload */
    MB_ERR_CRC,          /* CRC mismatch */
    MB_ERR_ADDRESS,      /* frame not addressed to this slave/master */
    MB_ERR_FUNCTION,     /* unexpected function code in a response */
    MB_ERR_EXCEPTION,    /* slave returned an exception response */
    MB_ERR_VALUE,        /* quantity/value out of the allowed range */
    MB_ERR_BUFFER,       /* output buffer too small */
    MB_ERR_TIMEOUT,      /* transport receive timed out */
    MB_ERR_TRANSPORT     /* transport callback reported an error */
} mb_status;

/* ---- CRC and framing ---------------------------------------------------- */

/* Modbus CRC16 (poly 0xA001, init 0xFFFF). Transmitted low byte first. */
uint16_t mb_crc16(const uint8_t *data, size_t len);

/* Build a complete RTU frame: [addr][func][payload...][crc lo][crc hi].
 * Returns frame length, or 0 on error (bad args / buffer too small). */
size_t mb_build_frame(uint8_t addr, uint8_t func,
                      const uint8_t *payload, size_t payload_len,
                      uint8_t *out, size_t out_cap);

/* Validate a frame (length + CRC) and split it. payload points into frame.
 * Returns MB_OK, MB_ERR_LENGTH, MB_ERR_CRC or MB_ERR_ARGUMENT. */
mb_status mb_parse_frame(const uint8_t *frame, size_t len,
                         uint8_t *addr_out, uint8_t *func_out,
                         const uint8_t **payload_out, size_t *payload_len_out);

/* ---- RTU silent-interval timing (pure functions) ------------------------ */

/* t3.5 inter-frame silent interval in microseconds for a baud rate.
 * Per spec: 3.5 character times (11 bits/char); above 19200 baud the
 * fixed value 1750 us is used. Returns 0 for baud == 0. */
uint32_t mb_t35_us(uint32_t baud);

/* t1.5 maximum intra-frame gap in microseconds (750 us above 19200). */
uint32_t mb_t15_us(uint32_t baud);

/* ---- Slave -------------------------------------------------------------- */

/* Register bank: caller-owned tables. Any table may be NULL with count 0,
 * in which case accesses to it answer with illegal-address exceptions.
 * coils/discrete are one byte per bit (0 or 1) for simplicity and speed
 * on small MCUs; holding/input are native uint16_t values. */
typedef struct {
    uint8_t  address;            /* 1..247 */
    uint8_t *coils;        uint16_t coil_count;
    uint8_t *discrete;     uint16_t discrete_count;
    uint16_t *holding;     uint16_t holding_count;
    uint16_t *input;       uint16_t input_count;
} mb_slave;

/* Process one request frame.
 * On MB_OK, *resp_len is the response length to transmit, or 0 when no
 * response must be sent (broadcast write, or frame for another address).
 * Malformed frames (bad CRC / truncated) also yield *resp_len == 0 with
 * an error status, matching Modbus behaviour of staying silent. */
mb_status mb_slave_process(const mb_slave *slave,
                           const uint8_t *request, size_t request_len,
                           uint8_t *response, size_t response_cap,
                           size_t *resp_len);

/* ---- Master request builders -------------------------------------------- */
/* Each returns the request frame length, or 0 on error. */

size_t mb_master_read(uint8_t addr, uint8_t func, uint16_t start,
                      uint16_t quantity, uint8_t *out, size_t out_cap);
size_t mb_master_write_coil(uint8_t addr, uint16_t index, int on,
                            uint8_t *out, size_t out_cap);
size_t mb_master_write_register(uint8_t addr, uint16_t index, uint16_t value,
                                uint8_t *out, size_t out_cap);
size_t mb_master_write_coils(uint8_t addr, uint16_t start,
                             const uint8_t *bits, uint16_t quantity,
                             uint8_t *out, size_t out_cap);
size_t mb_master_write_registers(uint8_t addr, uint16_t start,
                                 const uint16_t *values, uint16_t quantity,
                                 uint8_t *out, size_t out_cap);

/* ---- Master response parsers -------------------------------------------- */

/* Validate a response against the expected address/function (transaction
 * matching). On an exception response returns MB_ERR_EXCEPTION and, when
 * exception_out is non-NULL, stores the Modbus exception code. */
mb_status mb_master_check_response(const uint8_t *frame, size_t len,
                                   uint8_t expect_addr, uint8_t expect_func,
                                   uint8_t *exception_out);

/* Extract registers from a validated FC03/FC04 response. */
mb_status mb_master_parse_registers(const uint8_t *frame, size_t len,
                                    uint16_t *values_out, uint16_t max_values,
                                    uint16_t *count_out);

/* Extract bits (one byte each, 0/1) from a validated FC01/FC02 response. */
mb_status mb_master_parse_bits(const uint8_t *frame, size_t len,
                               uint8_t *bits_out, uint16_t max_bits,
                               uint16_t *count_out);

/* ---- Transport abstraction (HAL) ---------------------------------------- */

/* send:    transmit all bytes; return 0 on success.
 * receive: read up to cap bytes waiting at most timeout_ms; return the
 *          number of bytes read, 0 on timeout, negative on error. A
 *          typical implementation returns as soon as a complete frame
 *          (t3.5 gap) is available.
 * tick_ms: monotonic millisecond tick (HAL_GetTick, esp_timer, millis). */
typedef struct {
    int      (*send)(void *ctx, const uint8_t *data, size_t len);
    int      (*receive)(void *ctx, uint8_t *buf, size_t cap, uint32_t timeout_ms);
    uint32_t (*tick_ms)(void *ctx);
    void *ctx;
} mb_transport;

/* Send a request and wait for the matching response, retrying the whole
 * transaction up to `retries` extra times on timeout/CRC/mismatch.
 * Broadcast requests (addr 0) are sent once and return MB_OK with
 * *resp_len == 0. */
mb_status mb_master_transact(const mb_transport *transport,
                             const uint8_t *request, size_t request_len,
                             uint8_t *response, size_t response_cap,
                             size_t *resp_len,
                             uint32_t timeout_ms, unsigned retries,
                             uint8_t *exception_out);

#ifdef __cplusplus
}
#endif
#endif /* MODBUS_RTU_H */
