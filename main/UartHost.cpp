#include "UartHost.h"
#include <stdio.h>
#include <string.h>
#include "esp_timer.h"
#include "vpw_link.h"
#include "vpw_proto.h"

using namespace dpid;

uint32_t UartHost::nowMs() { return (uint32_t)(esp_timer_get_time() / 1000); }
void UartHost::log(const char* msg) { printf("%s\n", msg); }

// ---------------------------------------------------------------- events to DpidManager
void UartHost::push(uint8_t cmd, const uint8_t* d, uint8_t n) {
  if (qCount_ >= kQ) { eventsDropped++; return; }
  Ev& e = q_[(qHead_ + qCount_) % kQ];
  e.cmd = cmd;
  e.len = n > sizeof e.d ? sizeof e.d : n;
  if (e.len) memcpy(e.d, d, e.len);
  qCount_++;
}

bool UartHost::read(uint8_t& cmd, uint8_t* data, uint8_t& len) {
  if (!qCount_) return false;
  const Ev& e = q_[qHead_];
  cmd = e.cmd; len = e.len; memcpy(data, e.d, e.len);
  qHead_ = (qHead_ + 1) % kQ; qCount_--;
  return true;
}

// ---------------------------------------------------------------- transmit
bool UartHost::sendRaw(const uint8_t* b, uint8_t n) {
  settleTx();
  if (tx_ != TX_NONE || !link_send(b, n)) return false;
  tx_ = TX_RAW;
  return true;
}

bool UartHost::send(uint8_t cmd, const uint8_t* d, uint8_t n) {
  static const uint8_t kIdent = 0x4A;          // what DpidManager checks for (the real id is checked in vpw_link)
  settleTx();
  switch (cmd) {
    case CMD_IDENTIFY:
      if (!link_up()) return false;            // DpidManager keeps asking until the STM32 is there
      push(EV_ACK, &kIdent, 1);
      return true;

    case CMD_SET_CONFIG:                       // node address / NB mode: nothing to set in this firmware
      push(EV_ACK, nullptr, 0);
      return true;

    case CMD_RX_MODE:                          // the STM32 always forwards; this only gates EV_RX
      rxMode_ = n ? d[0] : 0;
      push(EV_ACK, nullptr, 0);
      return true;

    case CMD_SET_FILTER: {
      const uint8_t cnt = n ? d[0] : 0;
      if (cnt > 4 || n < 1 + cnt * 6) { push(EV_NACK, nullptr, 0); return true; }
      nFilt_ = cnt;
      if (cnt) memcpy(filt_, d + 1, cnt * 6u);
      push(EV_ACK, nullptr, 0);
      return true;
    }

    case CMD_SEND:
      if (n < 1 || n > VPW_TX_MAX) { push(EV_NACK, nullptr, 0); return true; }
      if (tx_ != TX_NONE || !link_send(d, n)) return false;
      tx_ = TX_SEND;                           // ACK/NACK follows from settleTx()
      return true;

    case CMD_REQUEST:                          // window hi, lo, max replies, frame...
      if (n < 7 || n - 3 > VPW_TX_MAX || reqActive_) { push(EV_NACK, nullptr, 0); return true; }
      if (tx_ != TX_NONE || !link_send(d + 3, n - 3)) return false;
      tx_ = TX_REQUEST;
      reqWindow_ = (uint16_t)((d[0] << 8) | d[1]);
      reqMax_ = d[2]; reqCount_ = 0;
      memcpy(reqHdr_, d + 3, 4);
      reqActive_ = true; reqSent_ = false;
      push(EV_ACK, nullptr, 0);
      return true;

    default:
      push(EV_NACK, nullptr, 0);
      return true;
  }
}

// Collect the STM32's answer to the frame going out.
void UartHost::settleTx() {
  if (tx_ == TX_NONE) return;
  const link_cmd_t r = link_result();
  if (r == LINK_CMD_PENDING) return;
  const Owner who = tx_;
  const bool ok = r == LINK_CMD_ACK;
  tx_ = TX_NONE;
  if (who == TX_SEND) push(ok ? EV_ACK : EV_NACK, nullptr, 0);
  if (who == TX_REQUEST) {
    if (!ok) requestDone(2);                   // could not be put on the bus
    else { reqSent_ = true; reqSentMs_ = nowMs(); }
  }
}

void UartHost::requestDone(uint8_t status) {
  const uint8_t d[4] = {status, reqCount_, 0, 0};
  push(EV_REQ_DONE, d, sizeof d);
  reqActive_ = false;
}

void UartHost::pump() {
  settleTx();
  if (reqActive_ && reqSent_ && nowMs() - reqSentMs_ >= reqWindow_) requestDone(reqCount_ ? 0 : 1);
}

// ---------------------------------------------------------------- receive
bool UartHost::passesFilter(const uint8_t* f, uint8_t n) const {
  if (nFilt_ == 0) return true;
  if (n < 3) return false;
  for (uint8_t i = 0; i < nFilt_; i++) {
    const uint8_t* F = filt_[i];
    if (((f[0] ^ F[0]) & F[3]) == 0 && ((f[1] ^ F[1]) & F[4]) == 0 && ((f[2] ^ F[2]) & F[5]) == 0) return true;
  }
  return false;
}

// Only a reply to the same mode (mode + 40, or 7F <mode>), so another poll answered in
// the same window can't be taken for it.
bool UartHost::matchesRequest(const uint8_t* f, uint8_t n) const {
  if (!reqActive_ || !reqSent_ || n < 5) return false;
  const bool functional = (reqHdr_[0] & 0x04) == 0;
  const bool addr = functional ? f[1] == (uint8_t)(reqHdr_[1] + 1) : (f[1] == reqHdr_[2] && f[2] == reqHdr_[1]);
  return addr && (f[3] == (uint8_t)(reqHdr_[3] + 0x40) || (f[3] == 0x7F && f[4] == reqHdr_[3]));
}

void UartHost::linkFrame(const uint8_t* f, uint8_t n, bool own) {
  settleTx();                                  // the ACK came before this frame: take it first
  if (own) return;
  if (tap_) tap_(f, n);
  if (matchesRequest(f, n)) {
    push(EV_RESPONSE, f, n);
    if (++reqCount_ >= reqMax_ && reqMax_) requestDone(0);
    return;
  }
  if (rxMode_ == 1 && passesFilter(f, n)) push(EV_RX, f, n);
}
