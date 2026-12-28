# J1850_to_CAN_Converter
Converts J1850VPW signals to CAN.  This is specifically designed for C5 Corvette to AIM Datalogger

c5_vpw_sniff_poll is the basic arduino sketch
  functionallity:
    Engine RPM - Can be turned on/off if external rpm is used on AIM unit
    Vehicle speed
    Throttle position as a percentage
    Coolant temp
    poll ABS
      wheel speed 
      steering angle
      Brake Pressure
    Oil Temp - Needs confirmation
    Trans Temp - Needs confirmation
    Oil Pressure - Needs confirmation/scaling
    Passive battery voltage - only updates when a new value is sent, else existing voltage is sent. 

c5_engine.dbc is the CAN configuration file for the AIM unit
  All channels above will be broadcast over 2 frames
  Assignment needs to be done in race studio. i.e. RPM needs to be mapped to be able to use for display tach.

## ESP32 bridge firmware (UART, ESP32-WROOM-32E)
The project in the repository root (`main/`) is the version for the bridge board. It is a native ESP-IDF project, built with v6.1.1. It runs the DPID gateway from `J1850_CAN_Bridge_DPID`, but reaches the J1850 bus through the board's STM32 over UART instead of an HC58 over SPI. `DpidManager` and `C5Gateway` are unedited copies from that project; `UartHost` replaces `Hc58Host`.

| Data | Source |
|---|---|
| RPM, speed, throttle, coolant, MAP | PCM DPID `FE`, polled with `$2A 01 FE FD` |
| Trans temp, oil pressure, battery, fuel level, MAF | PCM DPID `FD`, same request |
| Wheel speeds, steering, brake | ABS DPIDs 20 / 40 / 41 in one request, in turn with the PCM |
| Oil temp, intake air temp | once a second |

PIDs the PCM refuses in a DPID, or all of them if DPIDs do not start, are polled one at a time instead (MAP and MAF have no such fallback).

CAN output is `0x600`-`0x603` at 20 Hz, described by `c5_engine.dbc`. **This differs from the Arduino sketch in this repository:** fuel level is in percent instead of raw counts, and `0x603` (MAF, MAP, intake air temp) is new. Load the updated DBC in Race Studio.

The STM32 must run [J1850_CAN_Bridge_STM32_UART](https://github.com/ChrisSmith87/J1850_CAN_Bridge_STM32_UART) (device id `0x4B`), built with a `G0-` preset: the board has an STM32G031K8.

| ESP32 pin | Function |
|---|---|
| GPIO17 / GPIO16 | UART2 TX / RX to STM32 PB7 / PB6, 115200 8N1 |
| GPIO4 | STM32 reset, open-drain |
| GPIO21 / GPIO22 | CAN TX / RX |
| GPIO23 | CAN transceiver standby, low = on |
| GPIO32 | Red LED: solid = CAN fault, 2 Hz blink = no STM32 link |
| GPIO33 | Blue LED: flickers while CAN frames are acknowledged |

Pins are in `main/board.h` and match the KiCad schematic. Options (RPM source, DPID poll or stream, CAN speed, brake scaling) are in `main/config.h`; the DPID table is in `main/main.cpp`.

**Build and flash:** open the repository root in VS Code with the Espressif IDF extension, or run `idf.py build` in an ESP-IDF terminal. Connect a 3.3 V USB-UART adapter to J3, hold SW2 BOOT, tap SW1 RESET, release SW2, then run `idf.py -p COMx flash monitor`.

**Console (J3, 115200):** `c` CAN status, `l` STM32 link status, `f` CAN frames as sent, `s` start/stop a PCM Mode 22 scan, `m` time marker.

**Tests:** `test/test_logic.c` checks the UART protocol on a PC; the build command is at the top of the file. The DPID logic has its own tests in `J1850_CAN_Bridge_DPID/test`.

`c5_vpw_sniff_poll/` (ESP32 dev board + HC58) and `esp32/` (SPI link to the STM32) are the earlier Arduino versions and are not part of this build.
