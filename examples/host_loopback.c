/* Host loopback demo: master talks to slave in-process.
 * Developer: Zeraig Amine - MIT License. Build: make example */
#include "modbus_rtu.h"
#include <stdio.h>
#include <string.h>

static uint8_t coils[8];
static uint16_t holding[8] = { 235, 480, 1200, 60, 0, 0, 0, 0 }; /* temp x10, ... */
static mb_slave slave = { 1, coils, 8, NULL, 0, holding, 8, NULL, 0 };

typedef struct { const uint8_t *req; size_t req_len; } loopback;
static int lb_send(void *ctx, const uint8_t *d, size_t n)
{ loopback *l = ctx; l->req = d; l->req_len = n; return 0; }
static int lb_recv(void *ctx, uint8_t *b, size_t cap, uint32_t t)
{ loopback *l = ctx; size_t n = 0; (void)t;
  return mb_slave_process(&slave, l->req, l->req_len, b, cap, &n) == MB_OK ? (int)n : -1; }
static uint32_t lb_tick(void *ctx) { (void)ctx; return 0; }

static void hex(const char *label, const uint8_t *d, size_t n)
{ size_t i; printf("%s", label); for (i = 0; i < n; i++) printf("%02X ", d[i]); printf("\n"); }

int main(void)
{
    loopback lb = { NULL, 0 };
    mb_transport tr = { lb_send, lb_recv, lb_tick, &lb };
    uint8_t req[MB_MAX_FRAME], resp[MB_MAX_FRAME];
    size_t n, rn = 0;
    uint16_t values[4], count = 0;

    printf("Modbus RTU host loopback (slave addr 1, t3.5@9600 = %lu us)\n",
           (unsigned long)mb_t35_us(9600));

    n = mb_master_read(1, MB_FC_READ_HOLDING, 0, 4, req, sizeof req);
    hex("TX read holding[0..3]: ", req, n);
    if (mb_master_transact(&tr, req, n, resp, sizeof resp, &rn, 100, 2, NULL) != MB_OK) return 1;
    hex("RX response:           ", resp, rn);
    mb_master_parse_registers(resp, rn, values, 4, &count);
    printf("temperature=%.1f C  humidity=%.1f %%  pressure=%u hPa  fan=%u %%\n",
           values[0] / 10.0, values[1] / 10.0, values[2], values[3]);

    n = mb_master_write_coil(1, 0, 1, req, sizeof req);
    hex("TX write coil0=ON:     ", req, n);
    mb_master_transact(&tr, req, n, resp, sizeof resp, &rn, 100, 2, NULL);
    hex("RX echo:               ", resp, rn);
    printf("coil0 now %s\n", coils[0] ? "ON" : "OFF");

    n = mb_master_write_register(1, 3, 85, req, sizeof req);
    mb_master_transact(&tr, req, n, resp, sizeof resp, &rn, 100, 2, NULL);
    printf("fan setpoint now %u %%\n", holding[3]);
    return 0;
}
