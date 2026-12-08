#include "DCLabCan.h"

#include <SPI.h>
#include <mcp2515.h>

#include "DCLabEncoder.h"
#include "driver/twai.h"

namespace dclab {

namespace {

enum BusState : uint8_t {
  kStopped = 0,
  kRunning,
  kErrorPassive,
  kBusOff,
  kRecovering,
};

constexpr uint32_t kMcpTxWaitUs = 3000;   // wait this long for a free MCP2515 transmit buffer

bool timingFor(uint32_t bitrate, twai_timing_config_t& timing) {
  if (bitrate == 1000000) {
    twai_timing_config_t t = TWAI_TIMING_CONFIG_1MBITS();
    timing = t;
  } else if (bitrate == 500000) {
    twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS();
    timing = t;
  } else if (bitrate == 250000) {
    twai_timing_config_t t = TWAI_TIMING_CONFIG_250KBITS();
    timing = t;
  } else if (bitrate == 125000) {
    twai_timing_config_t t = TWAI_TIMING_CONFIG_125KBITS();
    timing = t;
  } else {
    return false;
  }
  return true;
}

bool mcpSpeedFor(uint32_t bitrate, CAN_SPEED& speed) {
  switch (bitrate) {
    case 1000000:
      speed = CAN_1000KBPS;
      return true;
    case 500000:
      speed = CAN_500KBPS;
      return true;
    case 250000:
      speed = CAN_250KBPS;
      return true;
    case 125000:
      speed = CAN_125KBPS;
      return true;
    default:
      return false;
  }
}

bool mcpClockFor(uint32_t crystalHz, CAN_CLOCK& clock) {
  switch (crystalHz) {
    case 8000000:
      clock = MCP_8MHZ;
      return true;
    case 16000000:
      clock = MCP_16MHZ;
      return true;
    case 20000000:
      clock = MCP_20MHZ;
      return true;
    default:
      return false;
  }
}

}  // namespace

CanBus::CanBus(int txPin, int rxPin, uint32_t bitrate) : txPin_(txPin), rxPin_(rxPin), bitrate_(bitrate) {}

CanBus CanBus::mcp2515(int csPin, uint32_t bitrate, uint32_t crystalHz) {
  CanBus bus;
  bus.interface_ = Interface::Mcp2515;
  bus.csPin_ = csPin;
  bus.bitrate_ = bitrate;
  bus.crystalHz_ = crystalHz;
  return bus;
}

// ------------------------------------------------------------------ start

bool CanBus::begin() {
  if (installed_) {
    return running_;
  }
  return interface_ == Interface::Mcp2515 ? beginMcp2515() : beginTwai();
}

bool CanBus::beginTwai() {
  twai_timing_config_t timing;
  if (!timingFor(bitrate_, timing)) {
    error_ = "unsupported bitrate (use 125000, 250000, 500000 or 1000000)";
    return false;
  }
  twai_general_config_t general =
      TWAI_GENERAL_CONFIG_DEFAULT(static_cast<gpio_num_t>(txPin_), static_cast<gpio_num_t>(rxPin_), TWAI_MODE_NORMAL);
  general.tx_queue_len = 32;
  general.rx_queue_len = 64;
  twai_filter_config_t filter = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  if (twai_driver_install(&general, &timing, &filter) != ESP_OK) {
    error_ = "twai_driver_install failed (CAN already used by other code?)";
    return false;
  }
  installed_ = true;
  if (twai_start() != ESP_OK) {
    error_ = "twai_start failed";
    return false;
  }
  running_ = true;
  state_ = kRunning;
  error_ = "";
  return true;
}

bool CanBus::beginMcp2515() {
  CAN_SPEED speed;
  CAN_CLOCK clock;
  if (!mcpSpeedFor(bitrate_, speed)) {
    error_ = "unsupported bitrate (use 125000, 250000, 500000 or 1000000)";
    return false;
  }
  if (!mcpClockFor(crystalHz_, clock)) {
    error_ = "MCP2515 crystal must be 8, 16 or 20 MHz (read the metal can on the module)";
    return false;
  }
  Encoder::beginSpiBus();   // shared SPI pins, also used by AS5047 encoders
  mcp_ = new MCP2515(static_cast<uint8_t>(csPin_), 10000000, &SPI);
  installed_ = true;
  mcp_->reset();
  if (mcp_->setBitrate(speed, clock) != MCP2515::ERROR_OK) {
    error_ = "MCP2515 not answering on SPI (check CS/SCK/MISO/MOSI wiring and module power)";
    return false;
  }
  if (mcp_->setNormalMode() != MCP2515::ERROR_OK) {
    error_ = "MCP2515 did not enter normal mode";
    return false;
  }
  running_ = true;
  state_ = kRunning;
  error_ = "";
  return true;
}

// ------------------------------------------------------------------ send

bool CanBus::send(uint32_t id, const void* data, uint8_t length, bool remote) {
  if (!running_) {
    txDropped_++;
    return false;
  }
  bool ok = interface_ == Interface::Mcp2515 ? sendMcp2515(id, data, length, remote) : sendTwai(id, data, length, remote);
  if (ok) {
    txCount_++;
  } else {
    txDropped_++;
  }
  return ok;
}

bool CanBus::sendTwai(uint32_t id, const void* data, uint8_t length, bool remote) {
  twai_message_t message = {};
  message.identifier = id;
  message.data_length_code = length;
  message.rtr = remote ? 1 : 0;
  if (data != nullptr && !remote) {
    memcpy(message.data, data, length);
  }
  return twai_transmit(&message, 0) == ESP_OK;
}

bool CanBus::sendMcp2515(uint32_t id, const void* data, uint8_t length, bool remote) {
  struct can_frame frame = {};
  frame.can_id = (id & CAN_SFF_MASK) | (remote ? CAN_RTR_FLAG : 0);
  frame.can_dlc = length;
  if (data != nullptr && !remote) {
    memcpy(frame.data, data, length);
  }
  // The MCP2515 has only 3 transmit buffers: wait briefly for one instead of dropping a command
  uint32_t started = micros();
  while (true) {
    MCP2515::ERROR result = mcp_->sendMessage(&frame);
    if (result == MCP2515::ERROR_OK) {
      return true;
    }
    if (result != MCP2515::ERROR_ALLTXBUSY || micros() - started > kMcpTxWaitUs) {
      return false;
    }
    delayMicroseconds(50);
  }
}

void CanBus::addListener(CanListener* listener) {
  if (listener == nullptr || listener->registered_) {
    return;
  }
  listener->nextListener_ = listeners_;
  listener->registered_ = true;
  listeners_ = listener;
}

// ------------------------------------------------------------------ receive

void CanBus::dispatch(uint32_t id, const uint8_t* data, uint8_t length, bool remote) {
  rxCount_++;
  uint8_t node = (id >> 5) & 0x3F;
  uint8_t command = id & 0x1F;
  if (command == 0x01 && !remote && length >= 5) {
    nodeSeenMs_[node] = millis();
    memcpy(&nodeError_[node], data, 4);
    nodeState_[node] = data[4];
  }
  for (CanListener* listener = listeners_; listener != nullptr; listener = listener->nextListener_) {
    listener->onCanFrame(id, data, length, remote);
  }
}

void CanBus::poll() {
  if (!installed_) {
    return;
  }
  if (interface_ == Interface::Mcp2515) {
    pollMcp2515();
  } else {
    pollTwai();
  }
}

void CanBus::pollTwai() {
  twai_message_t message;
  int budget = 64;
  while (budget-- > 0 && twai_receive(&message, 0) == ESP_OK) {
    if (!message.extd) {
      dispatch(message.identifier, message.data, message.data_length_code, message.rtr);
    }
  }

  uint32_t now = millis();
  if (now - lastStatusMs_ < 100) {
    return;
  }
  lastStatusMs_ = now;
  twai_status_info_t status;
  if (twai_get_status_info(&status) != ESP_OK) {
    return;
  }
  txErrors_ = status.tx_error_counter;
  rxErrors_ = status.rx_error_counter;
  if (status.state == TWAI_STATE_BUS_OFF) {
    busOffCount_++;
    running_ = false;
    state_ = kBusOff;
    error_ = "bus-off: check wiring, termination and bitrate";
    twai_initiate_recovery();
  } else if (status.state == TWAI_STATE_STOPPED) {
    state_ = kStopped;
    if (twai_start() == ESP_OK) {
      running_ = true;
    }
  } else if (status.state == TWAI_STATE_RECOVERING) {
    state_ = kRecovering;
  } else {
    running_ = true;
    state_ = (txErrors_ >= 128 || rxErrors_ >= 128) ? kErrorPassive : kRunning;
  }
}

void CanBus::pollMcp2515() {
  if (mcp_ == nullptr) {
    return;
  }
  struct can_frame frame;
  int budget = 32;
  while (budget-- > 0 && mcp_->readMessage(&frame) == MCP2515::ERROR_OK) {
    if (frame.can_id & CAN_EFF_FLAG) {
      continue;
    }
    dispatch(frame.can_id & CAN_SFF_MASK, frame.data, frame.can_dlc, (frame.can_id & CAN_RTR_FLAG) != 0);
  }

  uint32_t now = millis();
  if (now - lastStatusMs_ < 100) {
    return;
  }
  lastStatusMs_ = now;
  if (!running_) {
    return;   // setup failed: keep the error message from begin()
  }
  uint8_t flags = mcp_->getErrorFlags();
  txErrors_ = mcp_->errorCountTX();
  rxErrors_ = mcp_->errorCountRX();
  if (flags & (MCP2515::EFLG_RX0OVR | MCP2515::EFLG_RX1OVR)) {
    mcp_->clearRXnOVR();   // frames arrived faster than loop() polled; the next ones still come in
  }
  if (flags & MCP2515::EFLG_TXBO) {
    if (state_ != kBusOff) {
      busOffCount_++;
    }
    state_ = kBusOff;   // the MCP2515 recovers from bus-off on its own
    error_ = "bus-off: check wiring, termination and bitrate";
  } else if (flags & (MCP2515::EFLG_TXEP | MCP2515::EFLG_RXEP)) {
    state_ = kErrorPassive;
  } else {
    state_ = kRunning;
  }
}

const char* CanBus::stateName() const {
  if (!installed_) {
    return "off";
  }
  if (!running_ && state_ != kBusOff && state_ != kRecovering) {
    return "failed";
  }
  switch (state_) {
    case kRunning:
      return "running";
    case kErrorPassive:
      return "error-passive";
    case kBusOff:
      return "bus-off";
    case kRecovering:
      return "recovering";
    default:
      return "stopped";
  }
}

}  // namespace dclab
