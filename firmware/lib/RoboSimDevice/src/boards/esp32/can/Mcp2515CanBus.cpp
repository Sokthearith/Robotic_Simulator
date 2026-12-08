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
  last_setup_ms_ = millis();
  configured_ = setUp();
  healthy_ = configured_;
  last_status_ms_ = millis();
  return configured_;  // false: no chip, a wrong crystal for the rate, or MISO not wired
}

bool Mcp2515CanBus::setUp() {
  CAN_SPEED s;
  CAN_CLOCK c;
  return speed(config_.bitrate, &s) && crystal(config_.crystal_hz, &c) &&
         mcp_->reset() == MCP2515::ERROR_OK && mcp_->setBitrate(s, c) == MCP2515::ERROR_OK &&
         mcp_->setNormalMode() == MCP2515::ERROR_OK;
}

namespace {
constexpr uint8_t kInstructionRead = 0x03;
constexpr uint8_t kInstructionBitModify = 0x05;
constexpr uint8_t kTxb0Ctrl = 0x30;
constexpr uint8_t kTxReq = 0x08;
}  // namespace

void Mcp2515CanBus::bitModify(uint8_t address, uint8_t mask, uint8_t data) {
  spi_.beginTransaction(SPISettings(config_.spi_hz, MSBFIRST, SPI_MODE0));
  digitalWrite(config_.cs_pin, LOW);
  spi_.transfer(kInstructionBitModify);
  spi_.transfer(address);
  spi_.transfer(mask);
  spi_.transfer(data);
  digitalWrite(config_.cs_pin, HIGH);
  spi_.endTransaction();
}

uint8_t Mcp2515CanBus::readRegister(uint8_t address) {
  spi_.beginTransaction(SPISettings(config_.spi_hz, MSBFIRST, SPI_MODE0));
  digitalWrite(config_.cs_pin, LOW);
  spi_.transfer(kInstructionRead);
  spi_.transfer(address);
  const uint8_t value = spi_.transfer(0x00);
  digitalWrite(config_.cs_pin, HIGH);
  spi_.endTransaction();
  return value;
}

uint8_t Mcp2515CanBus::dropPending(uint32_t mask, uint32_t match) {
  uint8_t dropped = tx_.removeMatching(mask, match);
  if (mcp_ != nullptr && configured_ && !txb0_.extended && (txb0_.id & mask) == match &&
      (readRegister(kTxb0Ctrl) & kTxReq) != 0) {
    // Still pending: clear TXREQ (MCP2515 datasheet §3.5, aborting
    // transmission). TXB0 is free for the next frame at once; a frame
    // already on the wire completes or fails and is not retried.
    bitModify(kTxb0Ctrl, kTxReq, 0x00);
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

bool Mcp2515CanBus::sendFirst(const CanFrame& frame) {
  if (mcp_ == nullptr || !healthy_ || frame.len > 8 || !tx_.pushFront(frame)) {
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
  if (next == nullptr || mcp_ == nullptr || !configured_ ||
      (mcp_->getStatus() & kTxb0Busy) != 0) {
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
  if (!configured_) {
    // The chip never came up (begin() failed): not healthy until it does.
    // setUp() blocks 10-20 ms, so at most once a second.
    healthy_ = false;
    if (mcp_ != nullptr && now - last_setup_ms_ >= kSetupRetryMs) {
      last_setup_ms_ = now;
      configured_ = setUp();
    }
    if (!configured_) {
      return;
    }
  }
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
