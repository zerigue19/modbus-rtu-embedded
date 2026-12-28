/*
 * modbus_rtu.c - Portable Modbus RTU stack (master + slave)
 * Developer: Zeraig Amine - MIT License
 * Pure C99, no allocation, no globals, no OS calls.
 */
#include "modbus_rtu.h"
#include <string.h>

uint16_t mb_crc16(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFFu;
    size_t i;
    int bit;
    if (data == NULL) return 0;
    for (i = 0; i < len; i++) {
        crc = (uint16_t)(crc ^ data[i]);
        for (bit = 0; bit < 8; bit++) {
            if (crc & 1u) crc = (uint16_t)((crc >> 1) ^ 0xA001u);
            else          crc = (uint16_t)(crc >> 1);
        }
    }
    return crc;
}

size_t mb_build_frame(uint8_t addr, uint8_t func,
                      const uint8_t *payload, size_t payload_len,
                      uint8_t *out, size_t out_cap)
{
    size_t total = payload_len + 4u;
    uint16_t crc;
    if (out == NULL || (payload == NULL && payload_len > 0)) return 0;
    if (total > MB_MAX_FRAME || total > out_cap) return 0;
    out[0] = addr;
    out[1] = func;
    if (payload_len > 0) memcpy(out + 2, payload, payload_len);
    crc = mb_crc16(out, payload_len + 2u);
    out[payload_len + 2u] = (uint8_t)(crc & 0xFFu);
    out[payload_len + 3u] = (uint8_t)(crc >> 8);
    return total;
}

mb_status mb_parse_frame(const uint8_t *frame, size_t len,
                         uint8_t *addr_out, uint8_t *func_out,
                         const uint8_t **payload_out, size_t *payload_len_out)
{
    uint16_t crc, received;
    if (frame == NULL) return MB_ERR_ARGUMENT;
    if (len < 4u || len > MB_MAX_FRAME) return MB_ERR_LENGTH;
    crc = mb_crc16(frame, len - 2u);
    received = (uint16_t)(frame[len - 2u] | ((uint16_t)frame[len - 1u] << 8));
    if (crc != received) return MB_ERR_CRC;
    if (addr_out) *addr_out = frame[0];
    if (func_out) *func_out = frame[1];
    if (payload_out) *payload_out = frame + 2;
    if (payload_len_out) *payload_len_out = len - 4u;
    return MB_OK;
}

uint32_t mb_t35_us(uint32_t baud)
{
    if (baud == 0) return 0;
    if (baud > 19200u) return 1750u;
    /* 3.5 chars * 11 bits, rounded up */
    return (uint32_t)(((uint64_t)35u * 11u * 100000u + baud - 1u) / baud);
}

uint32_t mb_t15_us(uint32_t baud)
{
    if (baud == 0) return 0;
    if (baud > 19200u) return 750u;
    return (uint32_t)(((uint64_t)15u * 11u * 100000u + baud - 1u) / baud);
}

/* ---- slave internals ---------------------------------------------------- */

static size_t exception_response(uint8_t addr, uint8_t func, uint8_t code,
                                 uint8_t *out, size_t cap)
{
    return mb_build_frame(addr, (uint8_t)(func | 0x80u), &code, 1, out, cap);
}

static int range_ok(uint16_t start, uint16_t qty, uint16_t count)
{
    return qty > 0 && start < count && (uint32_t)start + qty <= count;
}

static uint16_t get16(const uint8_t *p)
{
    return (uint16_t)(((uint16_t)p[0] << 8) | p[1]);
}

static void put16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v >> 8);
    p[1] = (uint8_t)(v & 0xFFu);
}

mb_status mb_slave_process(const mb_slave *slave,
                           const uint8_t *request, size_t request_len,
                           uint8_t *response, size_t response_cap,
                           size_t *resp_len)
{
    uint8_t addr, func, exc = 0;
    const uint8_t *p;
    size_t plen;
    mb_status st;
    int broadcast;
    uint8_t payload[MB_MAX_FRAME];
    size_t out_len = 0;

    if (slave == NULL || request == NULL || response == NULL || resp_len == NULL)
        return MB_ERR_ARGUMENT;
    *resp_len = 0;
    st = mb_parse_frame(request, request_len, &addr, &func, &p, &plen);
    if (st != MB_OK) return st;                 /* stay silent */
    broadcast = (addr == MB_BROADCAST_ADDR);
    if (!broadcast && addr != slave->address) return MB_ERR_ADDRESS;

    switch (func) {
    case MB_FC_READ_COILS:
    case MB_FC_READ_DISCRETE: {
        const uint8_t *table = (func == MB_FC_READ_COILS) ? slave->coils : slave->discrete;
        uint16_t count = (func == MB_FC_READ_COILS) ? slave->coil_count : slave->discrete_count;
        uint16_t start, qty, i;
        size_t bytes;
        if (broadcast) return MB_OK;
        if (plen != 4u) { exc = MB_EX_ILLEGAL_VALUE; break; }
        start = get16(p); qty = get16(p + 2);
        if (qty == 0 || qty > MB_MAX_READ_BITS) { exc = MB_EX_ILLEGAL_VALUE; break; }
        if (table == NULL || !range_ok(start, qty, count)) { exc = MB_EX_ILLEGAL_ADDRESS; break; }
        bytes = ((size_t)qty + 7u) / 8u;
        payload[0] = (uint8_t)bytes;
        memset(payload + 1, 0, bytes);
        for (i = 0; i < qty; i++)
            if (table[start + i]) payload[1u + i / 8u] |= (uint8_t)(1u << (i % 8u));
        out_len = mb_build_frame(addr, func, payload, bytes + 1u, response, response_cap);
        break;
    }
    case MB_FC_READ_HOLDING:
    case MB_FC_READ_INPUT: {
        const uint16_t *table = (func == MB_FC_READ_HOLDING) ? slave->holding : slave->input;
        uint16_t count = (func == MB_FC_READ_HOLDING) ? slave->holding_count : slave->input_count;
        uint16_t start, qty, i;
        if (broadcast) return MB_OK;
        if (plen != 4u) { exc = MB_EX_ILLEGAL_VALUE; break; }
        start = get16(p); qty = get16(p + 2);
        if (qty == 0 || qty > MB_MAX_READ_REGS) { exc = MB_EX_ILLEGAL_VALUE; break; }
        if (table == NULL || !range_ok(start, qty, count)) { exc = MB_EX_ILLEGAL_ADDRESS; break; }
        payload[0] = (uint8_t)(qty * 2u);
        for (i = 0; i < qty; i++) put16(payload + 1u + (size_t)i * 2u, table[start + i]);
        out_len = mb_build_frame(addr, func, payload, (size_t)qty * 2u + 1u, response, response_cap);
        break;
    }
    case MB_FC_WRITE_COIL: {
        uint16_t index, value;
        if (plen != 4u) { exc = MB_EX_ILLEGAL_VALUE; break; }
        index = get16(p); value = get16(p + 2);
        if (value != 0xFF00u && value != 0x0000u) { exc = MB_EX_ILLEGAL_VALUE; break; }
        if (slave->coils == NULL || index >= slave->coil_count) { exc = MB_EX_ILLEGAL_ADDRESS; break; }
        slave->coils[index] = (value == 0xFF00u) ? 1u : 0u;
        if (!broadcast)
            out_len = mb_build_frame(addr, func, p, 4, response, response_cap);
        break;
    }
    case MB_FC_WRITE_REGISTER: {
        uint16_t index;
        if (plen != 4u) { exc = MB_EX_ILLEGAL_VALUE; break; }
        index = get16(p);
        if (slave->holding == NULL || index >= slave->holding_count) { exc = MB_EX_ILLEGAL_ADDRESS; break; }
        slave->holding[index] = get16(p + 2);
        if (!broadcast)
            out_len = mb_build_frame(addr, func, p, 4, response, response_cap);
        break;
    }
    case MB_FC_WRITE_COILS: {
        uint16_t start, qty, i;
        size_t bytes;
        if (plen < 5u) { exc = MB_EX_ILLEGAL_VALUE; break; }
        start = get16(p); qty = get16(p + 2);
        bytes = ((size_t)qty + 7u) / 8u;
        if (qty == 0 || qty > MB_MAX_WRITE_BITS || p[4] != bytes || plen != 5u + bytes) {
            exc = MB_EX_ILLEGAL_VALUE; break;
        }
        if (slave->coils == NULL || !range_ok(start, qty, slave->coil_count)) {
            exc = MB_EX_ILLEGAL_ADDRESS; break;
        }
        for (i = 0; i < qty; i++)
            slave->coils[start + i] = (uint8_t)((p[5u + i / 8u] >> (i % 8u)) & 1u);
        if (!broadcast) {
            memcpy(payload, p, 4);
            out_len = mb_build_frame(addr, func, payload, 4, response, response_cap);
        }
        break;
    }
    case MB_FC_WRITE_REGISTERS: {
        uint16_t start, qty, i;
        if (plen < 5u) { exc = MB_EX_ILLEGAL_VALUE; break; }
        start = get16(p); qty = get16(p + 2);
        if (qty == 0 || qty > MB_MAX_WRITE_REGS || p[4] != qty * 2u ||
            plen != 5u + (size_t)qty * 2u) {
            exc = MB_EX_ILLEGAL_VALUE; break;
        }
        if (slave->holding == NULL || !range_ok(start, qty, slave->holding_count)) {
            exc = MB_EX_ILLEGAL_ADDRESS; break;
        }
        for (i = 0; i < qty; i++) slave->holding[start + i] = get16(p + 5u + (size_t)i * 2u);
        if (!broadcast) {
            memcpy(payload, p, 4);
            out_len = mb_build_frame(addr, func, payload, 4, response, response_cap);
        }
        break;
    }
    default:
        if (broadcast) return MB_OK;
        exc = MB_EX_ILLEGAL_FUNCTION;
        break;
    }

    if (exc != 0) {
        if (broadcast) return MB_OK;            /* never answer broadcast */
        out_len = exception_response(addr, func, exc, response, response_cap);
        if (out_len == 0) return MB_ERR_BUFFER;
        *resp_len = out_len;
        return MB_OK;
    }
    if (!broadcast && out_len == 0 && func != 0) {
        /* A response was required but did not fit. */
        if (response_cap < 8u) return MB_ERR_BUFFER;
    }
    *resp_len = out_len;
    return MB_OK;
}

/* ---- master builders ---------------------------------------------------- */

size_t mb_master_read(uint8_t addr, uint8_t func, uint16_t start,
                      uint16_t quantity, uint8_t *out, size_t out_cap)
{
    uint8_t p[4];
    if (func < MB_FC_READ_COILS || func > MB_FC_READ_INPUT) return 0;
    if (quantity == 0) return 0;
    if ((func <= MB_FC_READ_DISCRETE && quantity > MB_MAX_READ_BITS) ||
        (func >= MB_FC_READ_HOLDING && quantity > MB_MAX_READ_REGS)) return 0;
    put16(p, start); put16(p + 2, quantity);
    return mb_build_frame(addr, func, p, 4, out, out_cap);
}

size_t mb_master_write_coil(uint8_t addr, uint16_t index, int on,
                            uint8_t *out, size_t out_cap)
{
    uint8_t p[4];
    put16(p, index); put16(p + 2, on ? 0xFF00u : 0x0000u);
    return mb_build_frame(addr, MB_FC_WRITE_COIL, p, 4, out, out_cap);
}

size_t mb_master_write_register(uint8_t addr, uint16_t index, uint16_t value,
                                uint8_t *out, size_t out_cap)
{
    uint8_t p[4];
    put16(p, index); put16(p + 2, value);
    return mb_build_frame(addr, MB_FC_WRITE_REGISTER, p, 4, out, out_cap);
}

size_t mb_master_write_coils(uint8_t addr, uint16_t start,
                             const uint8_t *bits, uint16_t quantity,
                             uint8_t *out, size_t out_cap)
{
    uint8_t p[MB_MAX_FRAME];
    size_t bytes;
    uint16_t i;
    if (bits == NULL || quantity == 0 || quantity > MB_MAX_WRITE_BITS) return 0;
    bytes = ((size_t)quantity + 7u) / 8u;
    put16(p, start); put16(p + 2, quantity);
    p[4] = (uint8_t)bytes;
    memset(p + 5, 0, bytes);
    for (i = 0; i < quantity; i++)
        if (bits[i]) p[5u + i / 8u] |= (uint8_t)(1u << (i % 8u));
    return mb_build_frame(addr, MB_FC_WRITE_COILS, p, 5u + bytes, out, out_cap);
}

size_t mb_master_write_registers(uint8_t addr, uint16_t start,
                                 const uint16_t *values, uint16_t quantity,
                                 uint8_t *out, size_t out_cap)
{
    uint8_t p[MB_MAX_FRAME];
    uint16_t i;
    if (values == NULL || quantity == 0 || quantity > MB_MAX_WRITE_REGS) return 0;
    put16(p, start); put16(p + 2, quantity);
    p[4] = (uint8_t)(quantity * 2u);
    for (i = 0; i < quantity; i++) put16(p + 5u + (size_t)i * 2u, values[i]);
    return mb_build_frame(addr, MB_FC_WRITE_REGISTERS, p,
                          5u + (size_t)quantity * 2u, out, out_cap);
}

/* ---- master parsers ----------------------------------------------------- */

mb_status mb_master_check_response(const uint8_t *frame, size_t len,
                                   uint8_t expect_addr, uint8_t expect_func,
                                   uint8_t *exception_out)
{
    uint8_t addr, func;
    const uint8_t *p;
    size_t plen;
    mb_status st = mb_parse_frame(frame, len, &addr, &func, &p, &plen);
    if (st != MB_OK) return st;
    if (addr != expect_addr) return MB_ERR_ADDRESS;
    if (func == (uint8_t)(expect_func | 0x80u)) {
        if (plen != 1u) return MB_ERR_LENGTH;
        if (exception_out) *exception_out = p[0];
        return MB_ERR_EXCEPTION;
    }
    if (func != expect_func) return MB_ERR_FUNCTION;
    return MB_OK;
}

mb_status mb_master_parse_registers(const uint8_t *frame, size_t len,
                                    uint16_t *values_out, uint16_t max_values,
                                    uint16_t *count_out)
{
    const uint8_t *p;
    size_t plen;
    uint16_t count, i;
    mb_status st;
    if (values_out == NULL || count_out == NULL) return MB_ERR_ARGUMENT;
    st = mb_parse_frame(frame, len, NULL, NULL, &p, &plen);
    if (st != MB_OK) return st;
    if (plen < 1u || (p[0] & 1u) || plen != (size_t)p[0] + 1u) return MB_ERR_LENGTH;
    count = (uint16_t)(p[0] / 2u);
    if (count > max_values) return MB_ERR_BUFFER;
    for (i = 0; i < count; i++) values_out[i] = get16(p + 1u + (size_t)i * 2u);
    *count_out = count;
    return MB_OK;
}

mb_status mb_master_parse_bits(const uint8_t *frame, size_t len,
                               uint8_t *bits_out, uint16_t max_bits,
                               uint16_t *count_out)
{
    const uint8_t *p;
    size_t plen;
    uint16_t count, i;
    mb_status st;
    if (bits_out == NULL || count_out == NULL) return MB_ERR_ARGUMENT;
    st = mb_parse_frame(frame, len, NULL, NULL, &p, &plen);
    if (st != MB_OK) return st;
    if (plen < 1u || plen != (size_t)p[0] + 1u) return MB_ERR_LENGTH;
    count = (uint16_t)(p[0] * 8u);
    if (count > max_bits) count = max_bits;
    for (i = 0; i < count; i++)
        bits_out[i] = (uint8_t)((p[1u + i / 8u] >> (i % 8u)) & 1u);
    *count_out = count;
    return MB_OK;
}

/* ---- transport transaction ---------------------------------------------- */

mb_status mb_master_transact(const mb_transport *transport,
                             const uint8_t *request, size_t request_len,
                             uint8_t *response, size_t response_cap,
                             size_t *resp_len,
                             uint32_t timeout_ms, unsigned retries,
                             uint8_t *exception_out)
{
    uint8_t addr, func;
    unsigned attempt;
    mb_status last = MB_ERR_TIMEOUT;

    if (transport == NULL || transport->send == NULL || transport->receive == NULL ||
        request == NULL || response == NULL || resp_len == NULL)
        return MB_ERR_ARGUMENT;
    if (mb_parse_frame(request, request_len, &addr, &func, NULL, NULL) != MB_OK)
        return MB_ERR_ARGUMENT;
    *resp_len = 0;

    for (attempt = 0; attempt <= retries; attempt++) {
        int n;
        if (transport->send(transport->ctx, request, request_len) != 0)
            return MB_ERR_TRANSPORT;
        if (addr == MB_BROADCAST_ADDR) return MB_OK;   /* no response */
        n = transport->receive(transport->ctx, response, response_cap, timeout_ms);
        if (n < 0) return MB_ERR_TRANSPORT;
        if (n == 0) { last = MB_ERR_TIMEOUT; continue; }
        last = mb_master_check_response(response, (size_t)n, addr, func, exception_out);
        if (last == MB_OK || last == MB_ERR_EXCEPTION) {
            *resp_len = (size_t)n;
            return last;
        }
        /* CRC / address / function mismatch: retry the transaction. */
    }
    return last;
}
