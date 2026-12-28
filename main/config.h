/* User options. Same names and defaults as J1850_CAN_Bridge_DPID.ino. */
#pragma once

#define J1850_RPM         1      /* 0 = RPM comes from the tach wire: sent as 0, valid flag 0 */
#define DPID_POLL_MODE    1      /* 1 = ask for both DPIDs each cycle ($2A 01 FE FD), taking turns with the ABS.
                                    0 = let the PCM stream them (rate 14): fewer updates, least bus load */

/* ---- CAN output to the AIM MXG ---- */
#define CAN_1MBPS         0      /* 0 = 500 kbps, 1 = 1 Mbps */
#define CAN_NO_ACK        0      /* 1 = bench test: transmit with no other node on the bus */
#define CAN_PERIOD_MS     50     /* 20 Hz */

/* Brake sensor volts -> percent: REST = 0 %, MAX = PCT_AT_MAX, clamped at 100 % */
#define BRAKE_V_REST      0.61f
#define BRAKE_V_MAX       2.39f
#define BRAKE_PCT_AT_MAX  90.0f

#define BATT_HOLD_MS      300000 /* battery/fuel broadcasts stay valid this long after the bus goes quiet */

/* ---- Console ---- */
#define STATUS_PRINT      1      /* decoded values every 250 ms */
#define SNIFF             0      /* 1 = print every frame heard (not our own) */

/* PCM Mode 22 scan (console 's') */
#define SCAN_FIRST        0x1100
#define SCAN_LAST         0x13FF

/* STM32 answers a send once the frame is on the bus; up to ~220 ms if arbitration is busy */
#define ACK_TIMEOUT_MS    300
