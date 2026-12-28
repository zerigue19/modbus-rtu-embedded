/* Host tests for modbus-rtu-embedded. Developer: Zeraig Amine, MIT. */
#include "modbus_rtu.h"
#include <stdio.h>
#include <string.h>

static int checks = 0, failures = 0;
#define CHECK(cond, name) do { checks++; \
    if (!(cond)) { failures++; printf("FAIL %s (line %d)\n", name, __LINE__); } \
    else printf("ok   %s\n", name); } while (0)

static uint8_t coils[16], discrete[16];
static uint16_t holding[16], input[16];
static mb_slave slave = { 1, coils, 16, discrete, 16, holding, 16, input, 16 };

static void reset_bank(void)
{
    int i;
    memset(coils, 0, sizeof coils);
    memset(discrete, 0, sizeof discrete);
    for (i = 0; i < 16; i++) { holding[i] = (uint16_t)(100 + i); input[i] = (uint16_t)(200 + i); }
    coils[0] = 1; coils[2] = 1; discrete[1] = 1;
}

/* master -> slave -> response round trip; returns response length */
static size_t roundtrip(const uint8_t *req, size_t req_len, uint8_t *resp, size_t cap)
{
    size_t resp_len = 0;
    mb_status st = mb_slave_process(&slave, req, req_len, resp, cap, &resp_len);
    if (st != MB_OK) return 0;
    return resp_len;
}

typedef struct { const uint8_t *req; size_t req_len; int drop_first; } loopback;
static int lb_send(void *ctx, const uint8_t *data, size_t len)
{
    loopback *lb = (loopback *)ctx; lb->req = data; lb->req_len = len;
    if (len > 0 && data[0] == 0) {  /* broadcast reaches the slave at once */
        uint8_t sink[MB_MAX_FRAME]; size_t n = 0;
        mb_slave_process(&slave, data, len, sink, sizeof sink, &n);
    }
    return 0;
}
static int lb_receive(void *ctx, uint8_t *buf, size_t cap, uint32_t timeout_ms)
{
    loopback *lb = (loopback *)ctx;
    size_t n = 0;
    (void)timeout_ms;
    if (lb->drop_first) { lb->drop_first = 0; return 0; }  /* simulate timeout */
    if (mb_slave_process(&slave, lb->req, lb->req_len, buf, cap, &n) != MB_OK) return -1;
    return (int)n;
}
static uint32_t lb_tick(void *ctx) { (void)ctx; return 0; }

int main(void)
{
    uint8_t req[MB_MAX_FRAME], resp[MB_MAX_FRAME];
    size_t n, rn;
    uint16_t values[8], count;
    uint8_t bits[16], exc = 0;
    reset_bank();

    /* CRC known vector: 01 03 00 00 00 0A -> C5 CD (low first) */
    {
        const uint8_t frame[] = {0x01,0x03,0x00,0x00,0x00,0x0A};
        uint16_t crc = mb_crc16(frame, sizeof frame);
        CHECK((crc & 0xFF) == 0xC5 && (crc >> 8) == 0xCD, "crc known vector C5 CD");
        CHECK(mb_crc16((const uint8_t *)"123456789", 9) == 0x4B37, "crc check value 0x4B37");
    }
    /* timing */
    CHECK(mb_t35_us(9600) == 4011, "t3.5 at 9600 baud = 4011us");
    CHECK(mb_t35_us(115200) == 1750, "t3.5 above 19200 = 1750us");
    CHECK(mb_t15_us(9600) == 1719, "t1.5 at 9600 baud = 1719us");
    CHECK(mb_t35_us(0) == 0, "t3.5 baud 0 rejected");

    /* FC03 read holding */
    n = mb_master_read(1, MB_FC_READ_HOLDING, 0, 3, req, sizeof req);
    CHECK(n == 8, "fc03 request length");
    rn = roundtrip(req, n, resp, sizeof resp);
    CHECK(rn == 11 && mb_master_check_response(resp, rn, 1, 3, NULL) == MB_OK, "fc03 response ok");
    CHECK(mb_master_parse_registers(resp, rn, values, 8, &count) == MB_OK &&
          count == 3 && values[0] == 100 && values[2] == 102, "fc03 values 100..102");

    /* FC04 read input */
    n = mb_master_read(1, MB_FC_READ_INPUT, 2, 2, req, sizeof req);
    rn = roundtrip(req, n, resp, sizeof resp);
    CHECK(mb_master_parse_registers(resp, rn, values, 8, &count) == MB_OK &&
          values[0] == 202 && values[1] == 203, "fc04 values 202,203");

    /* FC01 read coils / FC02 discrete */
    n = mb_master_read(1, MB_FC_READ_COILS, 0, 4, req, sizeof req);
    rn = roundtrip(req, n, resp, sizeof resp);
    CHECK(mb_master_parse_bits(resp, rn, bits, 16, &count) == MB_OK &&
          bits[0] == 1 && bits[1] == 0 && bits[2] == 1, "fc01 coil pattern");
    n = mb_master_read(1, MB_FC_READ_DISCRETE, 0, 2, req, sizeof req);
    rn = roundtrip(req, n, resp, sizeof resp);
    CHECK(mb_master_parse_bits(resp, rn, bits, 16, &count) == MB_OK &&
          bits[0] == 0 && bits[1] == 1, "fc02 discrete pattern");

    /* FC05 write coil + echo */
    n = mb_master_write_coil(1, 5, 1, req, sizeof req);
    rn = roundtrip(req, n, resp, sizeof resp);
    CHECK(coils[5] == 1 && rn == 8 && memcmp(req, resp, 8) == 0, "fc05 write + echo");
    /* FC06 write register */
    n = mb_master_write_register(1, 3, 0xBEEF, req, sizeof req);
    rn = roundtrip(req, n, resp, sizeof resp);
    CHECK(holding[3] == 0xBEEF && rn == 8, "fc06 write register");

    /* FC0F write coils */
    { const uint8_t b[4] = {1,1,0,1};
      n = mb_master_write_coils(1, 8, b, 4, req, sizeof req);
      rn = roundtrip(req, n, resp, sizeof resp);
      CHECK(rn == 8 && coils[8] == 1 && coils[10] == 0 && coils[11] == 1, "fc0f write coils"); }
    /* FC10 write registers */
    { const uint16_t v[3] = {10, 20, 30};
      n = mb_master_write_registers(1, 4, v, 3, req, sizeof req);
      rn = roundtrip(req, n, resp, sizeof resp);
      CHECK(rn == 8 && holding[4] == 10 && holding[6] == 30, "fc10 write registers"); }

    /* exceptions: illegal address / value / function */
    n = mb_master_read(1, MB_FC_READ_HOLDING, 14, 4, req, sizeof req);
    rn = roundtrip(req, n, resp, sizeof resp);
    CHECK(mb_master_check_response(resp, rn, 1, 3, &exc) == MB_ERR_EXCEPTION &&
          exc == MB_EX_ILLEGAL_ADDRESS, "exception illegal address");
    { uint8_t p[4] = {0,0,0,0}; /* qty 0 */
      n = mb_build_frame(1, 3, p, 4, req, sizeof req);
      rn = roundtrip(req, n, resp, sizeof resp);
      CHECK(mb_master_check_response(resp, rn, 1, 3, &exc) == MB_ERR_EXCEPTION &&
            exc == MB_EX_ILLEGAL_VALUE, "exception illegal value qty0"); }
    { uint8_t p[2] = {0,0};
      n = mb_build_frame(1, 0x11, p, 2, req, sizeof req);
      rn = roundtrip(req, n, resp, sizeof resp);
      CHECK(mb_master_check_response(resp, rn, 1, 0x11, &exc) == MB_ERR_EXCEPTION &&
            exc == MB_EX_ILLEGAL_FUNCTION, "exception illegal function"); }
    CHECK(mb_master_read(1, MB_FC_READ_HOLDING, 0, 126, req, sizeof req) == 0,
          "master rejects qty > 125");
    CHECK(mb_master_read(1, MB_FC_READ_COILS, 0, 2001, req, sizeof req) == 0,
          "master rejects bits > 2000");

    /* bad CRC / truncated / wrong address stay silent */
    n = mb_master_read(1, MB_FC_READ_HOLDING, 0, 1, req, sizeof req);
    req[n - 1] ^= 0xFF;
    { size_t rl = 99;
      CHECK(mb_slave_process(&slave, req, n, resp, sizeof resp, &rl) == MB_ERR_CRC && rl == 0,
            "bad crc silent"); }
    { size_t rl = 99;
      CHECK(mb_slave_process(&slave, req, 3, resp, sizeof resp, &rl) == MB_ERR_LENGTH && rl == 0,
            "truncated frame silent"); }
    n = mb_master_read(7, MB_FC_READ_HOLDING, 0, 1, req, sizeof req);
    { size_t rl = 99;
      CHECK(mb_slave_process(&slave, req, n, resp, sizeof resp, &rl) == MB_ERR_ADDRESS && rl == 0,
            "other address ignored"); }

    /* broadcast write applies, no response; broadcast read ignored */
    n = mb_master_write_register(0, 0, 777, req, sizeof req);
    { size_t rl = 99;
      CHECK(mb_slave_process(&slave, req, n, resp, sizeof resp, &rl) == MB_OK &&
            rl == 0 && holding[0] == 777, "broadcast write no response"); }
    n = mb_master_read(0, MB_FC_READ_HOLDING, 0, 1, req, sizeof req);
    { size_t rl = 99;
      CHECK(mb_slave_process(&slave, req, n, resp, sizeof resp, &rl) == MB_OK && rl == 0,
            "broadcast read ignored"); }

    /* transaction matching rejects wrong function */
    n = mb_master_read(1, MB_FC_READ_HOLDING, 0, 1, req, sizeof req);
    rn = roundtrip(req, n, resp, sizeof resp);
    CHECK(mb_master_check_response(resp, rn, 1, 4, NULL) == MB_ERR_FUNCTION,
          "response function mismatch");
    CHECK(mb_master_check_response(resp, rn, 2, 3, NULL) == MB_ERR_ADDRESS,
          "response address mismatch");

    /* transport transact with one dropped response -> retry succeeds */
    { loopback lb = { NULL, 0, 1 };
      mb_transport tr = { lb_send, lb_receive, lb_tick, &lb };
      size_t rl = 0;
      n = mb_master_read(1, MB_FC_READ_HOLDING, 0, 2, req, sizeof req);
      CHECK(mb_master_transact(&tr, req, n, resp, sizeof resp, &rl, 100, 2, NULL) == MB_OK &&
            rl > 0, "transact retry after timeout"); }
    { loopback lb = { NULL, 0, 0 };
      mb_transport tr = { lb_send, lb_receive, lb_tick, &lb };
      size_t rl = 0;
      n = mb_master_write_register(0, 1, 555, req, sizeof req);
      CHECK(mb_master_transact(&tr, req, n, resp, sizeof resp, &rl, 100, 0, NULL) == MB_OK &&
            rl == 0 && holding[1] == 555, "transact broadcast"); }

    /* two independent instances (no globals) */
    { uint8_t c2[4] = {0,0,0,0}; uint16_t h2[4] = {1,2,3,4};
      mb_slave s2 = { 9, c2, 4, NULL, 0, h2, 4, NULL, 0 };
      size_t rl = 0;
      n = mb_master_read(9, MB_FC_READ_HOLDING, 0, 1, req, sizeof req);
      CHECK(mb_slave_process(&s2, req, n, resp, sizeof resp, &rl) == MB_OK && rl == 7,
            "second slave instance"); }

    printf("\n%d checks, %d failures\n", checks, failures);
    return failures ? 1 : 0;
}
