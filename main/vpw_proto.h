/*
 * Host protocol of the STM32 UART firmware (J1850_CAN_Bridge_STM32_UART). Hardware independent.
 *
 *   02 LEN CMD data... 03      LEN = 1 (CMD) + data bytes
 */
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define VPW_STX           0x02
#define VPW_ETX           0x03

#define VPW_CMD_RX_MODE   0x01
#define VPW_CMD_SEND      0x02
#define VPW_CMD_IDENTIFY  0x49
#define VPW_EVT_ACK       0x06
#define VPW_EVT_NACK      0x15
#define VPW_EVT_RX        0x10    /* data[0] = flags, then the J1850 frame including CRC */
#define VPW_DEVICE_ID     0x4B    /* 0x4A = older firmware without the flags byte: not compatible */

#define VPW_F_CRC_OK      0x01
#define VPW_F_OWN         0x10    /* echo of a frame we sent */

#define VPW_LEN_MAX       16                    /* largest LEN the STM32 uses */
#define VPW_RAW_MAX       (VPW_LEN_MAX + 3)     /* STX LEN ... ETX */
#define VPW_TX_MAX        11                    /* J1850 bytes per Send, without CRC */

typedef struct {
    uint8_t cmd;
    uint8_t len;                    /* data bytes, without CMD */
    uint8_t data[VPW_LEN_MAX];
} vpw_msg_t;

typedef struct {
    uint8_t  buf[VPW_RAW_MAX];
    uint8_t  n;
    uint32_t resyncs;               /* bytes skipped while looking for a valid message */
} vpw_parser_t;

/* Add one byte, then call vpw_parser_next() until it returns false. */
void vpw_parser_push(vpw_parser_t *p, uint8_t b);
bool vpw_parser_next(vpw_parser_t *p, vpw_msg_t *m);
/* The line went quiet with a partial message pending: give up on its first byte. */
void vpw_parser_skip(vpw_parser_t *p);

/* Build one message; dst needs n + 4 bytes. Returns the size, 0 if n is too large. */
size_t vpw_build(uint8_t *dst, uint8_t cmd, const uint8_t *data, size_t n);

uint8_t vpw_crc(const uint8_t *d, size_t n);

#ifdef __cplusplus
}
#endif
