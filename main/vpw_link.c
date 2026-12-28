#include "vpw_link.h"

#include <stdio.h>
#include <string.h>

#include "board.h"
#include "config.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "vpw_proto.h"

#define IDENTIFY_PERIOD_MS  250
#define IDENTIFY_PER_RESET  8       /* reset the STM32 again after this many unanswered identifies */
#define MAX_ACK_TIMEOUTS    3       /* in a row, then the link counts as down */
#define PARTIAL_IDLE_MS     5       /* quiet this long inside a message = bytes were lost */
#define STM_BOOT_MS         100

typedef enum { ST_DOWN, ST_SET_RX_MODE, ST_UP } state_t;

static const char *TAG = "link";
static link_frame_cb_t s_cb;
static vpw_parser_t s_parser;
static link_stats_t s_stats;
static state_t s_state = ST_DOWN;
static link_cmd_t s_cmd = LINK_CMD_IDLE;
static uint32_t s_cmd_ms, s_identify_ms, s_byte_ms;
static uint8_t s_identify_tries, s_timeouts_in_row;

static uint32_t now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }

static void stm32_reset(void)
{
    gpio_set_level(PIN_STM_RST, 0);
    vTaskDelay(pdMS_TO_TICKS(5));
    gpio_set_level(PIN_STM_RST, 1);         /* open-drain: released, not driven high */
    vTaskDelay(pdMS_TO_TICKS(STM_BOOT_MS));
    uart_flush_input(STM_UART);
    memset(s_parser.buf, 0, sizeof(s_parser.buf));
    s_parser.n = 0;
}

static void send_cmd(uint8_t cmd, const uint8_t *data, size_t n)
{
    uint8_t raw[VPW_RAW_MAX + 1];
    size_t k = vpw_build(raw, cmd, data, n);
    if (k) uart_write_bytes(STM_UART, raw, k);
}

static void go_down(void)
{
    s_state = ST_DOWN;
    s_identify_tries = 0;
    s_identify_ms = now_ms();
}

static void on_ack(const vpw_msg_t *m, bool ok)
{
    if (s_state == ST_DOWN) {
        if (!ok || m->len != 1) return;     /* late answer to something else */
        if (m->data[0] != VPW_DEVICE_ID) {
            ESP_LOGE(TAG, "STM32 reports id %02X, need %02X: flash J1850_CAN_Bridge_STM32_UART",
                     m->data[0], VPW_DEVICE_ID);
            return;
        }
        const uint8_t on = 1;
        s_state = ST_SET_RX_MODE;
        s_cmd_ms = now_ms();
        send_cmd(VPW_CMD_RX_MODE, &on, 1);
        return;
    }
    if (s_state == ST_SET_RX_MODE) {
        if (m->len != 0) return;            /* second answer to a repeated identify */
        if (!ok) { go_down(); return; }
        s_state = ST_UP;
        s_timeouts_in_row = 0;
        ESP_LOGI(TAG, "STM32 link up");
        return;
    }
    if (s_cmd != LINK_CMD_PENDING || m->len != 0) return;
    s_timeouts_in_row = 0;
    if (ok) { s_cmd = LINK_CMD_ACK; s_stats.tx_ok++; }
    else    { s_cmd = LINK_CMD_NACK; s_stats.nacks++; }
}

static void on_msg(const vpw_msg_t *m)
{
    switch (m->cmd) {
    case VPW_EVT_ACK:  on_ack(m, true); break;
    case VPW_EVT_NACK: on_ack(m, false); break;
    case VPW_EVT_RX: {
        if (m->len < 3) break;              /* flags + at least one byte + CRC */
        const uint8_t *f = m->data + 1;
        uint8_t n = m->len - 2;             /* J1850 bytes before the CRC */
        /* The UART has no checksum of its own; the J1850 CRC covers it end to end. */
        if (!(m->data[0] & VPW_F_CRC_OK) || vpw_crc(f, n) != f[n]) { s_stats.crc_err++; break; }
        s_stats.rx_frames++;
        if (s_cb) s_cb(f, n + 1, (m->data[0] & VPW_F_OWN) != 0);
        break;
    }
    default: break;
    }
}

static void drain(void)
{
    vpw_msg_t m;
    while (vpw_parser_next(&s_parser, &m)) on_msg(&m);
}

void link_init(link_frame_cb_t cb)
{
    s_cb = cb;

    /* Set the level first so NRST is not pulsed while the pin is being configured */
    gpio_set_level(PIN_STM_RST, 1);
    const gpio_config_t rst = {
        .pin_bit_mask = 1ULL << PIN_STM_RST,
        .mode = GPIO_MODE_OUTPUT_OD,
    };
    ESP_ERROR_CHECK(gpio_config(&rst));

    const uart_config_t cfg = {
        .baud_rate = STM_UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(STM_UART, 2048, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(STM_UART, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(STM_UART, PIN_STM_UART_TX, PIN_STM_UART_RX,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    ESP_ERROR_CHECK(gpio_set_pull_mode(PIN_STM_UART_RX, GPIO_PULLUP_ONLY));  /* idle while the STM32 is in reset */

    stm32_reset();
    go_down();
}

void link_poll(void)
{
    uint8_t buf[64];
    int n = uart_read_bytes(STM_UART, buf, sizeof(buf), 1);
    uint32_t now = now_ms();

    if (n > 0) {
        s_byte_ms = now;
        for (int i = 0; i < n; i++) {
            vpw_parser_push(&s_parser, buf[i]);
            drain();
        }
    } else if (s_parser.n && now - s_byte_ms > PARTIAL_IDLE_MS) {
        while (s_parser.n) {
            vpw_parser_skip(&s_parser);
            drain();
        }
    }

    now = now_ms();
    switch (s_state) {
    case ST_DOWN:
        if (now - s_identify_ms < IDENTIFY_PERIOD_MS) break;
        if (s_identify_tries++ >= IDENTIFY_PER_RESET) {
            ESP_LOGW(TAG, "no valid answer from the STM32, resetting it");
            stm32_reset();
            s_identify_tries = 1;
        }
        s_identify_ms = now_ms();
        send_cmd(VPW_CMD_IDENTIFY, NULL, 0);
        break;
    case ST_SET_RX_MODE:
        if (now - s_cmd_ms > ACK_TIMEOUT_MS) go_down();
        break;
    case ST_UP:
        if (s_cmd == LINK_CMD_PENDING && now - s_cmd_ms > ACK_TIMEOUT_MS) {
            s_cmd = LINK_CMD_TIMEOUT;
            s_stats.ack_timeouts++;
            if (++s_timeouts_in_row >= MAX_ACK_TIMEOUTS) {
                ESP_LOGW(TAG, "STM32 stopped answering");
                go_down();
            }
        }
        break;
    }
}

bool link_up(void) { return s_state == ST_UP; }

bool link_send(const uint8_t *f, uint8_t n)
{
    if (s_state != ST_UP || s_cmd == LINK_CMD_PENDING || n == 0 || n > VPW_TX_MAX) return false;
    uint8_t d[1 + VPW_TX_MAX];
    d[0] = 0;                               /* flags: 1X (10.4 kbps) */
    memcpy(d + 1, f, n);
    s_cmd = LINK_CMD_PENDING;
    s_cmd_ms = now_ms();
    send_cmd(VPW_CMD_SEND, d, n + 1u);
    return true;
}

link_cmd_t link_result(void)
{
    link_cmd_t r = s_cmd;
    if (r != LINK_CMD_PENDING) s_cmd = LINK_CMD_IDLE;
    return r;
}

const link_stats_t *link_stats(void) { return &s_stats; }
uint32_t link_resyncs(void) { return s_parser.resyncs; }
