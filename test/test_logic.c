/* Tests for the STM32 UART protocol framing.
 * Build with any C compiler:  gcc -I../main test_logic.c ../main/vpw_proto.c -o t && ./t */
#include <stdio.h>
#include <string.h>
#include "vpw_proto.h"

static int fails, checks;
#define CHECK(c) do { checks++; if (!(c)) { fails++; printf("FAIL line %d: %s\n", __LINE__, #c); } } while (0)
#define F(...) (const uint8_t[]){__VA_ARGS__}, sizeof((const uint8_t[]){__VA_ARGS__})

static int feed(vpw_parser_t *p, const uint8_t *d, size_t n, vpw_msg_t *out, int max)
{
    int k = 0;
    vpw_msg_t m;
    for (size_t i = 0; i < n; i++) {
        vpw_parser_push(p, d[i]);
        while (vpw_parser_next(p, &m)) if (k < max) out[k++] = m;
    }
    return k;
}

static void test_proto(void)
{
    vpw_msg_t m[8];
    vpw_parser_t p = {0};
    uint8_t b[20];

    /* byte sequences from the STM32 firmware README */
    CHECK(vpw_build(b, VPW_CMD_IDENTIFY, NULL, 0) == 4 && !memcmp(b, "\x02\x01\x49\x03", 4));
    CHECK(vpw_build(b, VPW_CMD_RX_MODE, (const uint8_t *)"\x01", 1) == 5 && !memcmp(b, "\x02\x02\x01\x01\x03", 5));
    CHECK(vpw_build(b, VPW_CMD_SEND, F(0, 0x68, 0x6A, 0xF1, 0x01, 0x0C)) == 10 &&
          !memcmp(b, "\x02\x07\x02\x00\x68\x6A\xF1\x01\x0C\x03", 10));
    CHECK(vpw_build(b, VPW_CMD_SEND, b, 16) == 0);

    CHECK(feed(&p, F(2, 2, 6, 0x4B, 3), m, 8) == 1 && m[0].cmd == VPW_EVT_ACK && m[0].len == 1 && m[0].data[0] == 0x4B);
    CHECK(feed(&p, F(2, 1, 6, 3, 2, 1, 0x15, 3), m, 8) == 2 && m[1].cmd == VPW_EVT_NACK);
    /* payload full of STX/ETX values */
    CHECK(feed(&p, F(2, 6, 0x10, 0x41, 2, 3, 2, 3, 3), m, 8) == 1 && m[0].len == 5);
    CHECK(p.resyncs == 0);
    /* noise, bad length, then a good message */
    CHECK(feed(&p, F(0xFF, 0x00, 2, 0, 2, 200, 2, 1, 6, 3), m, 8) == 1 && m[0].cmd == VPW_EVT_ACK);
    /* false STX that claims to span two real messages: both must survive */
    CHECK(feed(&p, F(2, 9, 2, 1, 6, 3, 2, 2, 6, 0x4B, 3, 2, 1, 6, 3), m, 8) == 3);
    /* message with a byte lost, followed by a good one */
    CHECK(feed(&p, F(2, 5, 0x10, 0x41, 0x68, 3, 2, 1, 6, 3), m, 8) == 1);
    CHECK(p.n == 0);
    /* cut-short message, then silence */
    CHECK(feed(&p, F(2, 9, 0x10, 0x41), m, 8) == 0);
    while (p.n) { vpw_parser_skip(&p); CHECK(!vpw_parser_next(&p, m)); }
    /* largest message, every split */
    CHECK(feed(&p, F(2, 14, 0x10, 0x41, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 3), m, 8) == 1 && m[0].len == 13);

    CHECK(vpw_crc((const uint8_t *)"123456789", 9) == 0x4B);   /* CRC-8/SAE-J1850 check value */

    /* random garbage never overruns or wedges the parser */
    uint32_t r = 1;
    for (int i = 0; i < 200000; i++) {
        r = r * 1664525u + 1013904223u;
        uint8_t x = (r >> 24) & ((r >> 20) & 1 ? 0x03 : 0xFF);
        feed(&p, &x, 1, m, 8);
        if (p.n >= VPW_RAW_MAX) { CHECK(0); break; }
    }
    while (p.n) { vpw_parser_skip(&p); while (vpw_parser_next(&p, m)) {} }
    CHECK(feed(&p, F(2, 1, 6, 3), m, 8) == 1);
}

int main(void)
{
    test_proto();
    printf("%d checks, %d failed\n", checks, fails);
    return fails != 0;
}
