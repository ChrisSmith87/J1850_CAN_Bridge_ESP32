/* UART link to the STM32 J1850 coprocessor: framing, identify, command/ACK tracking. */
#pragma once
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    LINK_CMD_IDLE = 0,      /* nothing sent yet, or result already taken */
    LINK_CMD_PENDING,       /* waiting for ACK/NACK */
    LINK_CMD_ACK,
    LINK_CMD_NACK,          /* frame could not be put on the bus */
    LINK_CMD_TIMEOUT,       /* STM32 did not answer */
} link_cmd_t;

typedef struct {
    uint32_t rx_frames, tx_ok, nacks, ack_timeouts, crc_err;
} link_stats_t;

/* f = J1850 frame, n includes its CRC byte. own = echo of a frame we sent. */
typedef void (*link_frame_cb_t)(const uint8_t *f, uint8_t n, bool own);

void link_init(link_frame_cb_t cb);
/* Call continuously. Sleeps up to 1 ms waiting for bytes. */
void link_poll(void);
/* STM32 identified and answering */
bool link_up(void);
/* Put a J1850 frame (no CRC) on the bus. False if the link is down or a command is pending. */
bool link_send(const uint8_t *f, uint8_t n);
/* Result of the last link_send(). A final result is returned once, then IDLE. */
link_cmd_t link_result(void);
const link_stats_t *link_stats(void);
uint32_t link_resyncs(void);

#ifdef __cplusplus
}
#endif
