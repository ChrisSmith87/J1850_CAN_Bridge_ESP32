/*
 * C5 Corvette (GM Class 2 / J1850 VPW) -> CAN gateway for an AIM MXG, ESP32-WROOM-32E side.
 *
 *   car bus <-> STM32 (J1850 VPW) <-UART2-> ESP32 <-TWAI-> MXG
 *
 * Same logic, DPIDs and CAN frames as J1850_CAN_Bridge_DPID.ino, with the STM32 in place
 * of the HC58. PCM values come from two DPIDs defined with $2C and asked for with $2A;
 * ABS (one combined request) and cluster take turns with them. See C5Gateway.h for the
 * fallbacks.
 *
 * CAN out, 20 Hz: 0x600 engine, 0x601 chassis, 0x602 powertrain, 0x603 airflow.
 *
 * Console on J3 at 115200: c = CAN status, l = STM32 link, f = CAN frames as sent now,
 * s = start/stop a scan of PCM Mode 22 PIDs, m = time marker.
 */
#include <stdio.h>
#include <string.h>

#include "C5Gateway.h"
#include "DpidManager.h"
#include "UartHost.h"
#include "board.h"
#include "can_out.h"
#include "config.h"
#include "driver/uart_vfs.h"
#include "esp_attr.h"
#include "esp_check.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "vpw_link.h"

static uint32_t now_ms() { return (uint32_t)(esp_timer_get_time() / 1000); }

// ---------------------------------------------------------------- PCM DPIDs
// Each DPID holds up to 6 bytes, packed from position 1. All of these were accepted by the car.
static const dpid::DpidDef DPIDS[] = {
  { 0xFE, 5, { {0x000C, 2},     // slot 0: RPM          raw / 4
               {0x000D, 1},     // slot 1: speed        km/h
               {0x0011, 1},     // slot 2: throttle     raw * 100 / 255 %
               {0x0005, 1},     // slot 3: coolant      raw - 40 C
               {0x000B, 1} } }, // slot 4: MAP          kPa (absolute)
  { 0xFD, 5, { {0x1940, 1},     // slot 0: trans fluid  raw - 40 C (probable)
               {0x115C, 1},     // slot 1: oil pressure raw (kPa = raw * 4.326 - 110.313, unconfirmed)
               {0x1141, 1},     // slot 2: ignition voltage raw / 10 V
               {0x12C5, 1},     // slot 3: total fuel level raw * 100 / 255 %
               {0x0010, 2} } }, // slot 4: MAF          raw / 100 g/s
};
static const uint8_t NUM_DPIDS = sizeof(DPIDS) / sizeof(DPIDS[0]);
//                                    eng rpm spd tps clt iat  pt trans oilP batt fuel% fuelV fuelX        MAP MAF
static const c5::DpidMap DPID_MAP = { 0, 0, 1, 2, 3, 0xFF,   1, 0, 1, 2, 3, 0xFF, {0xFF, 0xFF}, 4, 4 };

static dpid::Config dpid_config() {
  dpid::Config c;
  c.rate = 0x14;                                // streaming rate, if poll mode is off
  c.skipRejected = true;                        // a refused PID is polled instead, the rest still works
  c.refreshMs = 4000;                           // streaming: the C5 stops ~10 s after each $2A
  c.staleMs = 600;
  c.firstFormat = DPID_POLL_MODE ? 4 : 0;
  c.pollIntervalMs = 40;                        // floor only: PCM and ABS requests take turns
  c.disableNormalComms = false;                 // keep false: $28 would silence the broadcasts
  return c;
}

static c5::Options gateway_options() {
  c5::Options o;
  o.useJ1850Rpm = J1850_RPM;
  o.brakeVRest = BRAKE_V_REST; o.brakeVMax = BRAKE_V_MAX; o.brakePctAtMax = BRAKE_PCT_AT_MAX;
  o.battHoldMs = BATT_HOLD_MS;
  return o;
}

struct App {
  UartHost host;
  dpid::Manager mgr{host, DPIDS, NUM_DPIDS, dpid_config()};
  c5::Gateway gw{mgr, DPIDS, DPID_MAP, gateway_options(),
                 [](void* h, const uint8_t* b, uint8_t n) { return static_cast<UartHost*>(h)->sendRaw(b, n); }, &host};
};
static App* app;                                // created in app_main(), once the timers run

// ---------------------------------------------------------------- battery across resets
// The broadcast only comes on change, so keep the last value in RTC memory (survives a
// reset or brownout, not a power-off).
RTC_NOINIT_ATTR static uint32_t rtc_batt_magic;
RTC_NOINIT_ATTR static float rtc_batt_v;
static const uint32_t BATT_MAGIC = 0xBA770001;

static void restore_battery() {
  if (esp_reset_reason() == ESP_RST_POWERON || rtc_batt_magic != BATT_MAGIC) return;
  if (!(rtc_batt_v >= 6.0f && rtc_batt_v <= 18.0f)) return;
  app->gw.bcBattV = rtc_batt_v;
  app->gw.battMs = now_ms() | 1;
  printf("Battery %.1f V restored from before the reset\n", rtc_batt_v);
}

static void save_battery() {
  static uint32_t saved_ms;
  if (!app->gw.battMs || app->gw.battMs == saved_ms) return;
  saved_ms = app->gw.battMs;
  rtc_batt_v = app->gw.bcBattV;
  rtc_batt_magic = BATT_MAGIC;
}

// ---------------------------------------------------------------- PCM Mode 22 scan ('s')
// Read-only. DPID and module polling pause meanwhile; CAN keeps going with stale values.
static bool scan_on, scan_wait, scan_got;
static uint16_t scan_pid, scan_hits;
static uint32_t scan_ms;

static void scan_start() {
  scan_on = true; scan_wait = false; scan_pid = SCAN_FIRST; scan_hits = 0;
  printf("---- SCAN PCM Mode 22 PIDs %04X-%04X (send 's' to stop) ----\n", SCAN_FIRST, SCAN_LAST);
}

static void scan_stop(const char* why) {
  scan_on = false;
  printf("---- SCAN %s: %u PIDs answered (at %04X); DPID polling resumes ----\n", why, scan_hits, scan_pid);
}

static void scan_task() {
  const uint32_t now = now_ms();
  if (scan_wait && (scan_got || now - scan_ms > 120)) {
    scan_wait = false;
    if (scan_pid >= SCAN_LAST) { scan_stop("done"); return; }
    scan_pid++;
  }
  if (scan_wait || now - scan_ms < 10) return;
  const uint8_t req[] = {0x6C, 0x10, 0xF1, 0x22, (uint8_t)(scan_pid >> 8), (uint8_t)scan_pid, 0x01};
  if (app->host.sendRaw(req, sizeof req)) { scan_wait = true; scan_got = false; scan_ms = now; }
}

static void scan_frame(const uint8_t* f, uint8_t n) {     // n includes the CRC byte
  if (!scan_on || !scan_wait || n < 6 || f[1] != 0xF1 || f[2] != 0x10) return;
  if (f[3] == 0x62 && n >= 8 && f[4] == (uint8_t)(scan_pid >> 8) && f[5] == (uint8_t)scan_pid) {
    scan_got = true; scan_hits++;
    printf("SCAN %04X:", scan_pid);
    for (uint8_t i = 6; i + 1 < n; i++) printf(" %02X", f[i]);
    printf("   first byte %3u = %.2f V\n", f[6], f[6] * 5.0f / 255.0f);
  } else if (f[3] == 0x7F && f[4] == 0x22) {
    scan_got = true;                                      // not supported: move on
  }
}

static void on_frame(const uint8_t* f, uint8_t n) {
  scan_frame(f, n);
  app->gw.onFrame(f, n, now_ms());
#if SNIFF
  printf("%8lu RX ", (unsigned long)now_ms());
  for (uint8_t i = 0; i + 1 < n; i++) printf("%02X ", f[i]);
  printf("\n");
#endif
}

// ---------------------------------------------------------------- CAN and LEDs
static_assert(c5::Frames::N == CAN_SLOTS, "one CAN slot per gateway frame");

static void can_task() {
  static uint32_t last;
  can_out_service();
  const uint32_t now = now_ms();
  if (now - last < CAN_PERIOD_MS) return;
  last = now;
  c5::Frames fr;
  app->gw.build(now, fr);
  for (int i = 0; i < CAN_SLOTS; i++) can_out_send(i, fr.id[i], fr.data[i]);
}

// Red: solid = CAN fault, 2 Hz blink = no STM32 link. Blue: flickers while CAN frames are acknowledged.
static void led_task() {
  static uint32_t last, last_sent;
  static bool blue;
  const uint32_t now = now_ms();
  if (now - last < 100) return;
  last = now;
  gpio_set_level(PIN_LED_FAULT, !link_up() ? (now / 250) & 1 : !can_out_healthy());
  const uint32_t sent = can_out_sent();
  blue = sent != last_sent && !blue;
  last_sent = sent;
  gpio_set_level(PIN_LED_CAN_ACT, blue);
}

// ---------------------------------------------------------------- console
static void print_link_status() {
  const link_stats_t* s = link_stats();
  printf("STM32 link %s | frames %lu | sent %lu | nack %lu | ack timeouts %lu | crc errors %lu | resync bytes %lu | events dropped %lu\n",
         link_up() ? "UP" : "DOWN", (unsigned long)s->rx_frames, (unsigned long)s->tx_ok, (unsigned long)s->nacks,
         (unsigned long)s->ack_timeouts, (unsigned long)s->crc_err, (unsigned long)link_resyncs(),
         (unsigned long)app->host.eventsDropped);
}

// 'f': the CAN frames as they are being sent now
static void print_frames() {
  c5::Gateway copy = app->gw;                             // build() counts frames; leave the real counter alone
  c5::Frames fr;
  copy.build(now_ms(), fr);
  for (uint8_t i = 0; i < c5::Frames::N; i++) {
    printf("  0x%03lX:", (unsigned long)fr.id[i]);
    for (uint8_t b = 0; b < 8; b++) printf(" %02X", fr.data[i][b]);
    printf("\n");
  }
}

static void print_status() {
  static uint32_t last, last_pk, last_t, last_pc;
  const uint32_t now = now_ms();
  if (!STATUS_PRINT || now - last < 250) return;
  const dpid::Manager& mgr = app->mgr;
  const c5::Gateway& gw = app->gw;
  const float pps = (mgr.stats.packets - last_pk) * 1000.0f / (now - last);
  last = now; last_pk = mgr.stats.packets;
  auto fresh = [now](uint32_t t, uint32_t lim) { return t && now - t < lim; };

  char iat[8] = "--", map[12] = "--", maf[16] = "--", batt[12] = "--", fuel[24] = "--";
  if (fresh(gw.iatMs, 3000)) snprintf(iat, sizeof iat, "%d", gw.iatC);
  if (fresh(gw.mapMs, 1000)) snprintf(map, sizeof map, "%ukPa", gw.mapKpa);
  if (fresh(gw.mafMs, 1000)) snprintf(maf, sizeof maf, "%.2fg/s", gw.mafRaw / 100.0f);
  if (fresh(gw.pcmBattMs, 2000)) snprintf(batt, sizeof batt, "%.1f", gw.pcmBattV);
  if (fresh(gw.pcmFuelPctMs, 2000)) snprintf(fuel, sizeof fuel, "%.1f%% (%u)", gw.pcmFuelPct, gw.pcmFuelPctRaw);

  printf(">> %s DPID %s %.0f/s%s fmt %u%s nrc %02X:%02X rearm %lu | RPM %.0f  kph %u  TPS %.1f%%  ECT %d  IAT %s  MAP %s  MAF %s | trans %d  oilP %u%s\n",
         link_up() ? "" : "NO STM32 LINK", mgr.stateName(), pps, gw.fallback() ? " (POLLING FALLBACK)" : "",
         mgr.startFormat(), mgr.startFormatFound() ? (mgr.startFormat() == 4 ? " poll" : " stream") : "?",
         mgr.stats.lastNrcMode, mgr.stats.lastNrc, (unsigned long)mgr.stats.rearms,
         fresh(gw.rpmMs, 1000) ? gw.rpm : 0.0f, fresh(gw.spdMs, 1000) ? gw.speedKph : 0,
         fresh(gw.tpsMs, 1000) ? gw.tpsPct : 0.0f, gw.cltC, iat, map, maf,
         (int)gw.transRaw - 40, gw.oilPRaw, (!mgr.slotOk(1, 0) || !mgr.slotOk(1, 1)) ? " (Mode 22)" : "");
  printf("   wheels %u %u %u %u  brake %.2fV  steer %.1f  oil %d  batt %.1fV (PCM %s bcast %.1f)  fuel %.1f%% (12C5 %s bcast %u) | ABS %s polls %lu ok %lu t/o %lu | CAN %lu/%lu\n",
         gw.wheelRaw[0], gw.wheelRaw[1], gw.wheelRaw[2], gw.wheelRaw[3], gw.brakeV, gw.steerEF / 4.0f,
         (int)gw.oilB - 40, gw.battV, batt, gw.bcBattV, gw.fuelPct, fuel, gw.fuelRaw,
         gw.absCombined() ? "comb" : "single", (unsigned long)gw.pollsSent, (unsigned long)gw.pollsOk,
         (unsigned long)gw.pollTimeouts, (unsigned long)can_out_sent(), (unsigned long)can_out_failed());

  // Once a second: where the poll-mode cycle time goes
  if (now - last_t < 1000) return;
  const float cps = (mgr.pollCount() - last_pc) * 1000.0f / (now - last_t);
  last_t = now; last_pc = mgr.pollCount();
  const int cyc = cps > 0.1f ? (int)(1000.0f / cps) : 0;
  printf("   timing: %.1f cycles/s = %d ms each | PCM reply %u ms  ABS reply %u ms  other %d ms\n",
         cps, cyc, mgr.stats.pollReplyMs, gw.absReplyMs, cyc ? cyc - (int)mgr.stats.pollReplyMs - (int)gw.absReplyMs : 0);
}

static void console_init() {
  // Buffered output, so printing does not stall the UART link and CAN timing
  ESP_ERROR_CHECK(uart_driver_install(CONSOLE_UART, 256, 4096, 0, NULL, 0));
  uart_vfs_dev_use_driver(CONSOLE_UART);
}

static void console_task() {
  static int marks;
  uint8_t c;
  if (uart_read_bytes(CONSOLE_UART, &c, 1, 0) != 1) return;
  switch (c) {
    case 'c': can_out_print_status(); break;
    case 'l': print_link_status(); break;
    case 'f': print_frames(); break;
    case 's': if (scan_on) scan_stop("stopped"); else scan_start(); break;
    case 'm': printf("%8lu ---- MARK %d ----\n", (unsigned long)now_ms(), ++marks); break;
    default: break;
  }
}

// ---------------------------------------------------------------- start
static void gpio_init() {
  gpio_set_level(PIN_LED_FAULT, 0);
  gpio_set_level(PIN_LED_CAN_ACT, 0);
  gpio_config_t leds = {};
  leds.pin_bit_mask = (1ULL << PIN_LED_FAULT) | (1ULL << PIN_LED_CAN_ACT);
  leds.mode = GPIO_MODE_OUTPUT;
  ESP_ERROR_CHECK(gpio_config(&leds));

  // SPI traces to the STM32, unused with the UART firmware: inputs without pulls
  gpio_config_t spi = {};
  spi.pin_bit_mask = (1ULL << 12) | (1ULL << 14) | (1ULL << 25) | (1ULL << 26) | (1ULL << 27);
  spi.mode = GPIO_MODE_INPUT;
  ESP_ERROR_CHECK(gpio_config(&spi));
}

extern "C" void app_main(void) {
  console_init();
  gpio_init();
  static App the_app;
  app = &the_app;

  char err[64];
  if (!app->mgr.validate(err, sizeof err)) printf("DPID table error: %s\n", err);
  app->mgr.onPacket([](void*, uint8_t idx, uint8_t, const uint8_t* d, uint32_t t) { app->gw.onDpid(idx, d, t); }, nullptr);
  app->host.onFrame(on_frame);
  restore_battery();
  can_out_init();
  link_init([](const uint8_t* f, uint8_t n, bool own) { app->host.linkFrame(f, n, own); });
  printf("C5 DPID gateway started (CAN 0x600-0x603). Keys: c CAN, l link, f frames, s scan, m mark\n");

  for (;;) {
    link_poll();
    app->host.pump();
    if (scan_on) {
      scan_task();
    } else {
      app->mgr.poll();
      app->gw.pollTask(now_ms());
      print_status();
    }
    save_battery();
    can_task();
    led_task();
    console_task();
  }
}
