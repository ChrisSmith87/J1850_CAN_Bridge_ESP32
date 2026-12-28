#include "can_out.h"

#include <stdatomic.h>
#include <stdio.h>
#include <string.h>

#include "board.h"
#include "config.h"
#include "esp_attr.h"
#include "esp_err.h"
#include "esp_timer.h"
#include "esp_twai.h"
#include "esp_twai_onchip.h"

#define RECOVER_PERIOD_MS 250

/* The driver keeps a pointer to the frame until it has been sent, so each CAN ID has its
 * own buffer, and it is only rewritten once on_tx_done has released it. */
typedef struct {
    twai_frame_t frame;
    uint8_t data[8];
    atomic_bool busy;
} slot_t;

static twai_node_handle_t s_node;
static slot_t s_slot[CAN_SLOTS];
static atomic_uint s_sent;
static uint32_t s_failed;

static bool IRAM_ATTR on_tx_done(twai_node_handle_t node, const twai_tx_done_event_data_t *e, void *ctx)
{
    (void)node; (void)ctx;
    for (int i = 0; i < CAN_SLOTS; i++) {
        if (e->done_tx_frame == &s_slot[i].frame) {
            if (e->is_tx_success) atomic_fetch_add(&s_sent, 1);
            atomic_store(&s_slot[i].busy, false);
        }
    }
    return false;
}

void can_out_init(void)
{
    for (int i = 0; i < CAN_SLOTS; i++) {
        s_slot[i].frame.header.dlc = 8;
        s_slot[i].frame.buffer = s_slot[i].data;
        s_slot[i].frame.buffer_len = 8;
    }

    const gpio_config_t alt = { .pin_bit_mask = 1ULL << PIN_CAN_RX_ALT, .mode = GPIO_MODE_INPUT };
    ESP_ERROR_CHECK(gpio_config(&alt));

    const twai_onchip_node_config_t cfg = {
        .io_cfg = {
            .tx = PIN_CAN_TX,
            .rx = PIN_CAN_RX,
            .quanta_clk_out = GPIO_NUM_NC,
            .bus_off_indicator = GPIO_NUM_NC,
        },
        .bit_timing.bitrate = CAN_1MBPS ? 1000000 : 500000,
        .fail_retry_cnt = -1,               /* keep trying, so output resumes when the MXG powers up */
        .tx_queue_depth = CAN_SLOTS,
        .flags.enable_self_test = CAN_NO_ACK,
    };
    ESP_ERROR_CHECK(twai_new_node_onchip(&cfg, &s_node));
    const twai_event_callbacks_t cbs = { .on_tx_done = on_tx_done };
    ESP_ERROR_CHECK(twai_node_register_event_callbacks(s_node, &cbs, NULL));

    /* Take the transceiver out of standby only once TX is driven recessive by the controller */
    gpio_set_level(PIN_CAN_STB, 0);
    const gpio_config_t stb = { .pin_bit_mask = 1ULL << PIN_CAN_STB, .mode = GPIO_MODE_OUTPUT };
    ESP_ERROR_CHECK(gpio_config(&stb));

    ESP_ERROR_CHECK(twai_node_enable(s_node));
}

static twai_error_state_t get_state(void)
{
    twai_node_status_t st = {0};
    twai_node_get_info(s_node, &st, NULL);
    return st.state;
}

bool can_out_send(int slot, uint32_t id, const uint8_t data[8])
{
    slot_t *s = &s_slot[slot];
    if (atomic_load(&s->busy) || get_state() == TWAI_ERROR_BUS_OFF) {
        s_failed++;
        return false;
    }
    s->frame.header.id = id;
    memcpy(s->data, data, 8);
    atomic_store(&s->busy, true);
    if (twai_node_transmit(s_node, &s->frame, 0) != ESP_OK) {
        atomic_store(&s->busy, false);
        s_failed++;
        return false;
    }
    return true;
}

void can_out_service(void)
{
    static uint32_t last;
    uint32_t now = (uint32_t)(esp_timer_get_time() / 1000);
    if (now - last < RECOVER_PERIOD_MS) return;
    last = now;
    if (get_state() == TWAI_ERROR_BUS_OFF) twai_node_recover(s_node);
}

bool can_out_healthy(void)
{
    twai_error_state_t st = get_state();
    return st == TWAI_ERROR_ACTIVE || st == TWAI_ERROR_WARNING;
}

uint32_t can_out_sent(void) { return atomic_load(&s_sent); }
uint32_t can_out_failed(void) { return s_failed; }

void can_out_print_status(void)
{
    twai_node_status_t st = {0};
    twai_node_record_t rec = {0};
    if (twai_node_get_info(s_node, &st, &rec) != ESP_OK) { printf("CAN: could not read status\n"); return; }
    const char *name = st.state == TWAI_ERROR_ACTIVE ? "ACTIVE" :
                       st.state == TWAI_ERROR_WARNING ? "WARNING" :
                       st.state == TWAI_ERROR_PASSIVE ? "PASSIVE" : "BUS-OFF";
    int waiting = 0;
    for (int i = 0; i < CAN_SLOTS; i++) waiting += atomic_load(&s_slot[i].busy);
    printf("CAN state %s | waiting %d | sent %lu | skipped %lu | tx errors %u | rx errors %u | bus errors %lu\n",
           name, waiting, (unsigned long)can_out_sent(), (unsigned long)s_failed,
           st.tx_error_count, st.rx_error_count, (unsigned long)rec.bus_err_num);
    printf("  healthy = ACTIVE, waiting 0, errors 0. PASSIVE with tx errors 128 = nobody is acknowledging\n"
           "  (wrong bitrate, no termination, CAN-H/L swapped, or the MXG CAN input is off).\n");
}
