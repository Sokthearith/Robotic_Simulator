// The native builds compile every library source: this file is empty there,
// and on an ESP32 build without autowp-mcp2515 too.
#if defined(ESP_PLATFORM)

#include "Mcp2515CanBus.h"

#if defined(ROBOSIM_HAS_MCP2515)

#include <Arduino.h>
#include <string.h>

#include <new>

namespace robosim {
namespace esp32 {

namespace {

bool speed(uint32_t bitrate, CAN_SPEED* out) {
  switch (bitrate) {
    case 125000:
      *out = CAN_125KBPS;
      return true;
    case 250000:
      *out = CAN_250KBPS;
      return true;
    case 500000:
      *out = CAN_500KBPS;
      return true;
    case 1000000:
      *out = CAN_1000KBPS;
      return true;
    default:
      return false;
  }
}

bool crystal(uint32_t hz, CAN_CLOCK* out) {
  switch (hz) {
    case 8000000:
      *out = MCP_8MHZ;
      return true;
    case 16000000:
      *out = MCP_16MHZ;
      return true;
    case 20000000:
      *out = MCP_20MHZ;
      return true;
    default:
      return false;
  }
}

}  // namespace

Mcp2515CanBus::~Mcp2515CanBus() {
  if (mcp_ != nullptr) {
    mcp_->~MCP2515();
  }
}

bool Mcp2515CanBus::begin() {
  healthy_ = false;
  CAN_SPEED s;
  CAN_CLOCK c;
  if (!speed(config_.bitrate, &s) || !crystal(config_.crystal_hz, &c) || config_.cs_pin < 0) {
    return false;
  }
  if (mcp_ == nullptr) {
    spi_.begin(config_.sck_pin, config_.miso_pin, config_.mosi_pin, config_.cs_pin);
    mcp_ = new (storage_) MCP2515(static_cast<uint8_t>(config_.cs_pin), config_.spi_hz, &spi_);
  }
  tx_.clear();
  if (!setUp()) {
    return false;  // no chip, a wrong crystal for the rate, or MISO not wired
  }
  healthy_ = true;
  last_status_ms_ = millis();
  return true;
}

bool Mcp2515CanBus::setUp() {
  CAN_SPEED s;
  CAN_CLOCK c;
  return speed(config_.bitrate, &s) && crystal(config_.crystal_hz, &c) &&
         mcp_->reset() == MCP2515::ERROR_OK && mcp_->setBitrate(s, c) == MCP2515::ERROR_OK &&
         mcp_->setNormalMode() == MCP2515::ERROR_OK;
}

uint8_t Mcp2515CanBus::dropPending(uint32_t mask, uint32_t match) {
  uint8_t dropped = tx_.removeMatching(mask, match);
  constexpr uint8_t kTxb0Busy = 0x04;
  if (mcp_ != nullptr && (mcp_->getStatus() & kTxb0Busy) != 0 && (txb0_.id & mask) == match) {
    // Still waiting for the bus: abort it. A reset is the only abort this
    // library offers; the receive buffers are lost with it (a frame or two).
    healthy_ = setUp();
    ++dropped;
  }
  stats_.tx_dropped += dropped;
  return dropped;
}

bool Mcp2515CanBus::send(const CanFrame& frame) {
  if (mcp_ == nullptr || !healthy_ || frame.len > 8 || !tx_.push(frame)) {
    ++stats_.tx_dropped;
    return false;
  }
  ++stats_.sent;
  pump();
  return true;
}

void Mcp2515CanBus::pump() {
  // READ STATUS bit 2: TXB0CNTRL.TXREQ, the buffer still waits for the bus.
  constexpr uint8_t kTxb0Busy = 0x04;
  const CanFrame* next = tx_.front();
  if (next == nullptr || mcp_ == nullptr || (mcp_->getStatus() & kTxb0Busy) != 0) {
    return;
  }
  const CanFrame& frame = *next;
  struct can_frame m;
  memset(&m, 0, sizeof(m));
  m.can_id = frame.extended ? ((frame.id & CAN_EFF_MASK) | CAN_EFF_FLAG) : (frame.id & CAN_SFF_MASK);
  if (frame.rtr) {
    m.can_id |= CAN_RTR_FLAG;
  }
  m.can_dlc = frame.len;
  if (!frame.rtr) {
    memcpy(m.data, frame.data, frame.len);
  }
  // TXREQ is set either way; a failure only reports an error flag of the
  // buffer (lost arbitration, a bus error), which the chip retries itself.
  if (mcp_->sendMessage(MCP2515::TXB0, &m) != MCP2515::ERROR_OK) {
    ++stats_.bus_errors;
  }
  txb0_ = frame;
  tx_.pop();
}

bool Mcp2515CanBus::receive(CanFrame* frame) {
  if (mcp_ == nullptr) {
    return false;
  }
  refresh(false);
  pump();
  struct can_frame m;
  if (mcp_->readMessage(&m) != MCP2515::ERROR_OK) {
    return false;
  }
  frame->extended = (m.can_id & CAN_EFF_FLAG) != 0;
  frame->rtr = (m.can_id & CAN_RTR_FLAG) != 0;
  frame->id = frame->extended ? (m.can_id & CAN_EFF_MASK) : (m.can_id & CAN_SFF_MASK);
  frame->len = m.can_dlc > 8 ? 8 : m.can_dlc;
  memset(frame->data, 0, sizeof(frame->data));
  if (!frame->rtr) {
    memcpy(frame->data, m.data, frame->len);
  }
  ++stats_.received;
  return true;
}

void Mcp2515CanBus::refresh(bool force) {
  const uint32_t now = millis();
  if (!force && now - last_status_ms_ < kStatusPeriodMs) {
    return;
  }
  last_status_ms_ = now;
  flags_ = mcp_->getErrorFlags();
  if ((flags_ & (MCP2515::EFLG_RX0OVR | MCP2515::EFLG_RX1OVR)) != 0) {
    ++stats_.rx_overruns;  // at least one frame lost since the last read
    mcp_->clearRXnOVR();
  }
  if ((flags_ & (MCP2515::EFLG_TXEP | MCP2515::EFLG_RXEP)) != 0) {
    ++stats_.bus_errors;  // error passive: many errors on the wire
  }
  healthy_ = (flags_ & MCP2515::EFLG_TXBO) == 0;  // bus off: the chip recovers on its own
  if (!healthy_) {
    tx_.clear();  // stale commands mustn't reach the drive when the bus comes back
  }
}

}  // namespace esp32
}  // namespace robosim

#endif  // ROBOSIM_HAS_MCP2515
#endif  // ESP_PLATFORM
