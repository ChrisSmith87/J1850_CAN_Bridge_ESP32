// UartHost: presents the STM32 UART firmware (vpw_link) to DpidManager as the coprocessor
// it expects (host protocol v2.1 subset), the way Hc58Host does for the XC68HC58.
// The UART firmware only knows "send a frame" and "frame heard", so requests, reply
// matching, filters and RX mode are handled here.
#pragma once
#include "DpidManager.h"

class UartHost : public dpid::HostIo {
 public:
  void pump();        // call every loop pass, after link_poll()
  // Every valid frame heard, CRC byte included (link_init callback).
  void linkFrame(const uint8_t* f, uint8_t n, bool own);
  // Frame outside DpidManager (module polls, scan); DpidManager sees no ACK for it.
  // false = link down or a frame still going out: try again later.
  bool sendRaw(const uint8_t* b, uint8_t n);

  // dpid::HostIo
  bool send(uint8_t cmd, const uint8_t* data, uint8_t len) override;
  bool read(uint8_t& cmd, uint8_t* data, uint8_t& len) override;
  uint32_t nowMs() override;
  void log(const char* msg) override;

  // Tap for all frames from other modules, CRC byte included.
  typedef void (*FrameFn)(const uint8_t* f, uint8_t n);
  void onFrame(FrameFn fn) { tap_ = fn; }

  uint32_t eventsDropped = 0;

 private:
  enum Owner : uint8_t { TX_NONE, TX_RAW, TX_SEND, TX_REQUEST };
  struct Ev { uint8_t cmd, len; uint8_t d[16]; };
  static const uint8_t kQ = 32;

  void push(uint8_t cmd, const uint8_t* d, uint8_t n);
  void settleTx();
  void requestDone(uint8_t status);
  bool matchesRequest(const uint8_t* f, uint8_t n) const;
  bool passesFilter(const uint8_t* f, uint8_t n) const;

  FrameFn tap_ = nullptr;
  Owner tx_ = TX_NONE;
  Ev q_[kQ]; uint8_t qHead_ = 0, qCount_ = 0;
  uint8_t rxMode_ = 0;
  uint8_t nFilt_ = 0, filt_[4][6];

  bool reqActive_ = false, reqSent_ = false;
  uint8_t reqHdr_[4] = {0};
  uint8_t reqMax_ = 0, reqCount_ = 0;
  uint16_t reqWindow_ = 0;
  uint32_t reqSentMs_ = 0;
};
