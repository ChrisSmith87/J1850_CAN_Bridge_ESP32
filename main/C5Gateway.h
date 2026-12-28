// C5Gateway: turns C5 Corvette J1850 data into the AIM CAN frames described by
// c5_engine.dbc (0x600 engine, 0x601 chassis, 0x602 powertrain), byte for byte
// the same as canTask() in c5_vpw_sniff_poll.ino.
//
// Sources:
//   PCM DPID stream (DpidManager)   RPM, speed, throttle, coolant, IAT, trans temp, oil pressure
//   one-shot $2A polls              ABS 0x28 DPIDs 20 (wheels), 40 (steering), 41 (brake),
//                                   asked together in one request ($2A 01 20 40 41);
//                                   cluster 0x60 DPID 12 (oil temp), once a second
// In poll mode the PCM request and the ABS request take strict turns, so both get
// about the same update rate (~10/s each on the C5).
//   Mode 22 polls (fallback)        PCM 1940 / 115C, only if the PCM refused them in the DPID
//   passive broadcasts              RPM 88 1B 10 10, coolant 68 49 10 10,
//                                   battery A8 73 60 08, fuel A8 83 10 13
// Portable C++ (no Arduino) so the frame bytes can be tested on a PC.
#pragma once
#include <stdint.h>
#include "DpidManager.h"

namespace c5 {

// Index of each signal in the DPID table the sketch passes in (see DpidBridgeHC58.ino).
struct DpidMap {
  uint8_t engIdx;                                  // DPID holding RPM/speed/TPS/coolant/IAT
  uint8_t rpmSlot, spdSlot, tpsSlot, cltSlot, iatSlot;
  uint8_t ptIdx;                                   // DPID holding trans temp / oil pressure
  uint8_t transSlot, oilPSlot;
  uint8_t battSlot;                                // ignition voltage slot in ptIdx, 0xFF = none
  uint8_t fuelPctSlot, fuelVSlot;                  // fuel level test slots in ptIdx (serial only), 0xFF = none
  uint8_t fuelXSlot[2];                            // right-tank sender candidates (serial only), 0xFF = none
  uint8_t mapSlot;                                 // MAP (kPa, 1 byte) slot in engIdx, 0xFF = none
  uint8_t mafSlot;                                 // MAF (0.01 g/s, 2 bytes) slot in ptIdx, 0xFF = none
};

struct Options {
  bool     useJ1850Rpm   = true;     // J1850_RPM in the c5 sketch
  float    brakeVRest    = 0.61f;
  float    brakeVMax     = 2.39f;
  float    brakePctAtMax = 90.0f;
  // Battery and fuel are broadcast only at key-on and when they change, so a steady value
  // can go unrepeated for a long time. They stay valid as long as the bus is active (any
  // frame within busQuietMs), and after that for battHoldMs from the last broadcast.
  uint32_t battHoldMs    = 300000;   // BATT_HOLD_MS (also used for fuel)
  float    pcmBattScale  = 0.1f;     // PID 1141 raw -> volts (matches the cluster broadcast on the car)
  // Fuel level on CAN (0x602 bytes 5-6) is a percentage, 0.01 % per bit: from the PCM's total
  // fuel level PID (12C5, raw x 100 / 255) while it is fresh, else from the cluster broadcast,
  // converted with these (about 347.5 counts per US gallon, 18.5 gal C5 tank).
  float    fuelGalPerCount = 0.002878f;
  float    fuelTankGal     = 18.5f;
  uint32_t busQuietMs    = 3000;
  uint32_t pollTimeoutMs = 80;
  uint32_t pollGapMs     = 10;       // pause between module polls (leaves bus time for the stream)
  uint32_t absTimeoutMs  = 120;      // combined ABS request: three replies to wait for
  uint32_t oilEveryMs    = 1000;     // cluster oil temp changes slowly: once a second is plenty
  uint32_t iatEveryMs    = 1000;     // IAT (Mode 01 PID 0F) when it isn't in a DPID: once a second
  bool     absCombined   = true;     // ask ABS DPIDs 20/40/41 in one request (falls back by itself)
  uint8_t  node          = 0xF1;
};

// 0x600 engine, 0x601 chassis, 0x602 powertrain, 0x603 airflow (MAF, MAP, IAT).
struct Frames { static const uint8_t N = 4; uint32_t id[N]; uint8_t data[N][8]; };

class Gateway {
 public:
  // Module polls go out through this (Hc58Host::sendRaw in the sketch).
  typedef bool (*SendFn)(void* ctx, const uint8_t* b, uint8_t n);

  Gateway(dpid::Manager& mgr, const dpid::DpidDef* defs, const DpidMap& map,
          const Options& opt, SendFn send, void* sendCtx);

  void onDpid(uint8_t index, const uint8_t* data, uint32_t now);   // DpidManager packet callback
  void onFrame(const uint8_t* f, uint8_t n, uint32_t now);         // every frame heard (CRC included)
  void pollTask(uint32_t now);                                     // call every loop pass
  void build(uint32_t now, Frames& out);                           // the three AIM frames

  // current values (public for the status print)
  float rpm = 0, tpsPct = 0, brakeV = 0, battV = 0;
  // Battery from two sources: the PCM (PID 1141 in the DPID, every cycle) and the cluster
  // broadcast (only on change). CAN uses the PCM value while it is fresh, else the broadcast.
  float pcmBattV = 0, bcBattV = 0; uint32_t pcmBattMs = 0;
  // Fuel level from the PCM, under test (shown on serial only; CAN still uses the broadcast):
  // a percent PID (12C5 in the sketch, raw x 100 / 255) and a sender-volts PID (raw x 5 / 255).
  float pcmFuelPct = 0, pcmFuelV = 0; uint8_t pcmFuelPctRaw = 0, pcmFuelVRaw = 0;
  uint32_t pcmFuelPctMs = 0, pcmFuelVMs = 0;
  float fuelPct = 0;                 // what CAN sends (PCM 12C5, or the broadcast converted)
  // Right-tank sender candidates (PIDs 1154 / 1156 in the sketch), raw byte and volts (x 5 / 255).
  uint8_t fuelXRaw[2] = {0, 0}; uint32_t fuelXMs[2] = {0, 0};
  int   cltC = 0, iatC = 0;
  uint16_t mafRaw = 0; uint8_t mapKpa = 0;     // MAF 0.01 g/s per bit, MAP kPa
  uint32_t mafMs = 0, mapMs = 0;
  uint16_t speedKph = 0, fuelRaw = 0;
  uint8_t wheelRaw[4] = {0, 0, 0, 0}, oilB = 0, transRaw = 0, oilPRaw = 0;
  int16_t steerEF = 0;
  uint32_t iatMs = 0, rpmMs = 0, spdMs = 0, tpsMs = 0, cltMs = 0, wheelMs = 0, brakeMs = 0, steerMs = 0,
           oilMs = 0, battMs = 0, fuelMs = 0, transMs = 0, oilPMs = 0;
  uint32_t pollsSent = 0, pollsOk = 0, pollTimeouts = 0;
  uint16_t absReplyMs = 0;     // combined ABS request sent -> third reply in (smoothed)

  // Module items are always polled. PCM items are polled only when the DPID
  // stream can't carry them: the PCM refused that PID, or no DPID packet for 3 s.
  enum Item : uint8_t { P_ABS, P_WHEEL, P_STEER, P_BRAKE, P_OIL, P_IAT,
                        P_RPM, P_SPD, P_TPS, P_CLT, P_TRANS, P_OILP, P_COUNT };
  bool polling(Item it) const;
  bool fallback() const { return fallback_; }
  bool awaiting() const { return awaiting_; }
  bool absCombined() const { return absCombined_; }   // false = ABS didn't answer the combined request

 private:
  void done(Item it, uint32_t now);
  void absReply(Item single, uint8_t bit, uint32_t now);
  dpid::Manager& mgr_;
  const dpid::DpidDef* defs_;
  DpidMap map_;
  Options opt_;
  SendFn send_; void* sendCtx_;
  uint16_t counter_ = 0;
  bool awaiting_ = false; uint8_t awaitItem_ = 0; uint32_t reqMs_ = 0, lastDoneMs_ = 0;
  uint8_t next_ = 0;
  uint32_t lastFrameMs_ = 0;
  bool held(uint32_t t, uint32_t now) const;
  bool fallback_ = false; uint32_t lastRunMs_ = 0, lastPackets_ = 0;
  uint8_t fails_[P_COUNT] = {0};
  uint32_t holdoff_[P_COUNT] = {0};
  bool eligible(Item it, uint32_t now) const;
  bool absCombined_ = true; uint8_t absGot_ = 0, absPartial_ = 0;
  uint32_t lastOilReqMs_ = 0, lastIatReqMs_ = 0, seenPollCount_ = 0; uint8_t turns_ = 0;
  bool absThisCycle_ = false;
  bool iatInDpid() const;
};

}  // namespace c5
