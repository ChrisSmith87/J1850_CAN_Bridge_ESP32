#include "vpw_proto.h"
#include <string.h>

static void drop(vpw_parser_t *p, uint8_t k)
{
    p->n -= k;
    memmove(p->buf, p->buf + k, p->n);
}

void vpw_parser_skip(vpw_parser_t *p)
{
    if (p->n) {
        drop(p, 1);
        p->resyncs++;
    }
}

void vpw_parser_push(vpw_parser_t *p, uint8_t b)
{
    if (p->n == sizeof(p->buf)) vpw_parser_skip(p);   /* cannot happen if next() is drained */
    p->buf[p->n++] = b;
}

bool vpw_parser_next(vpw_parser_t *p, vpw_msg_t *m)
{
    /* On any mismatch only the first byte is dropped, so a real message hidden behind
     * a false STX is still found. */
    while (p->n) {
        if (p->buf[0] != VPW_STX) { vpw_parser_skip(p); continue; }
        if (p->n < 2) return false;
        uint8_t len = p->buf[1];
        if (len == 0 || len > VPW_LEN_MAX) { vpw_parser_skip(p); continue; }
        if (p->n < len + 3) return false;
        if (p->buf[len + 2] != VPW_ETX) { vpw_parser_skip(p); continue; }
        m->cmd = p->buf[2];
        m->len = len - 1;
        memcpy(m->data, p->buf + 3, m->len);
        drop(p, len + 3);
        return true;
    }
    return false;
}

size_t vpw_build(uint8_t *dst, uint8_t cmd, const uint8_t *data, size_t n)
{
    if (n + 1 > VPW_LEN_MAX) return 0;
    dst[0] = VPW_STX;
    dst[1] = (uint8_t)(n + 1);
    dst[2] = cmd;
    if (n) memcpy(dst + 3, data, n);
    dst[3 + n] = VPW_ETX;
    return n + 4;
}

uint8_t vpw_crc(const uint8_t *d, size_t n)
{
    uint8_t crc = 0xFF;
    while (n--) {
        crc ^= *d++;
        for (int i = 0; i < 8; i++) crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x1D) : (uint8_t)(crc << 1);
    }
    return crc ^ 0xFF;
}
