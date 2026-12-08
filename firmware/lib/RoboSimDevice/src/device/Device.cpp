#include "device/Device.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#if ROBOSIM_TEXTS_IN_FLASH
#include <avr/pgmspace.h>
#endif

namespace robosim {

using protocol::DeviceState;
using protocol::DroppedLine;
using protocol::DropReason;
using protocol::HostMessage;
using protocol::HostType;
using protocol::OptionalChannel;
using protocol::TelemetryField;

namespace {

const char* const kDefaultFeatures[] = {"set_zero"};

constexpr const char* kUnsupportedVersion = "UNSUPPORTED_VERSION";
constexpr const char* kUnknownType = "UNKNOWN_TYPE";
constexpr const char* kInvalid = "INVALID";
constexpr const char* kNotEnabled = "NOT_ENABLED";
constexpr const char* kStopped = "STOPPED";
constexpr const char* kConfig = "CONFIG";
constexpr const char* kEstop = "ESTOP";

constexpr size_t kMsgSize = 96;

// The NACK and FAULT texts below (about 1 KB) are written TEXT("..."). On AVR
// every string literal is copied into RAM at start-up, so there
// (ROBOSIM_TEXTS_IN_FLASH, config.h) they stay in flash and are copied into a
// kMsgSize stack buffer only when a message is sent. Elsewhere TEXT() is the
// literal itself and text() hands it back: the same bytes on the wire.
#undef TEXT  // (Windows headers have one)
#if ROBOSIM_TEXTS_IN_FLASH
#define TEXT(literal) PSTR(literal)
#else
#define TEXT(literal) (literal)
#endif

/// A TEXT() ready to send: in `buffer` (kMsgSize bytes) if it was in flash.
const char* text(char* buffer, const char* t) {
#if ROBOSIM_TEXTS_IN_FLASH
  strncpy_P(buffer, t, kMsgSize - 1);
  buffer[kMsgSize - 1] = '\0';
  return buffer;
#else
  (void)buffer;
  return t;
#endif
}

/// snprintf() of a TEXT() format into `buffer` (kMsgSize bytes). The
/// arguments themselves (%s) are in RAM.
#if !ROBOSIM_TEXTS_IN_FLASH
__attribute__((format(printf, 2, 3)))
#endif
const char* formatText(char* buffer, const char* format, ...) {
  va_list args;
  va_start(args, format);
#if ROBOSIM_TEXTS_IN_FLASH
  vsnprintf_P(buffer, kMsgSize, format, args);
#else
  vsnprintf(buffer, kMsgSize, format, args);
#endif
  va_end(args);
  return buffer;
}

StopMode toChannelMode(protocol::StopMode mode) {
  switch (mode) {
    case protocol::StopMode::Hold:
      return StopMode::Hold;
    case protocol::StopMode::Disable:
      return StopMode::Disable;
    case protocol::StopMode::Decel:
      break;
  }
  return StopMode::Decel;
}

/// The FAULT `msg` for a fault a channel latched (FakeDevice's texts where it
/// has one), as a TEXT(): pass it through text() before sending it.
const char* faultText(Fault code) {
  switch (code) {
    case Fault::Limit:
      return TEXT("position outside the configured limits");
    case Fault::FollowingError:
      return TEXT("the motor isn't following its target (stall or collision?)");
    case Fault::Encoder:
      return TEXT("encoder lost, implausible jump, or magnet missing");
    case Fault::Overcurrent:
      return TEXT("driver overcurrent");
    case Fault::Overtemp:
      return TEXT("driver overtemperature");
    case Fault::Undervoltage:
      return TEXT("driver undervoltage");
    case Fault::Watchdog:
      return TEXT("link silent too long");
    case Fault::Estop:
      return TEXT("E-stop input active");
    case Fault::None:
      break;
  }
  return TEXT("");
}

/// A motion message that a STOP for `stopped` channels discards (§5).
bool isMotionFor(const HostMessage& q, bool all, uint8_t ch) {
  switch (q.type) {
    case HostType::SetPosition:
      return all || q.set_position.ch == ch;
    case HostType::SetVelocity:
      return all || q.set_velocity.ch == ch;
    case HostType::Enable:
      return all || !q.enable.present || q.enable.ch == ch;
    default:
      return false;
  }
}

/// Whether the message would be answered at all ("ack": false → no ACK, no NACK).
bool wantsReply(const HostMessage& q) {
  if (q.type == HostType::SetPosition) return q.set_position.wantsAck();
  if (q.type == HostType::SetVelocity) return q.set_velocity.wantsAck();
  return true;
}

/// CONFIGURE_JOINT's motor or encoder "type" against the supported list.
/// A missing (or null) "type" is fine; any other type than a listed string isn't.
bool typeSupported(const char* object, const protocol::StringList& list) {
  char type[48];
  if (protocol::settingString(object, "type", type, sizeof(type))) {
    for (uint8_t i = 0; i < list.count; ++i) {
      if (strcmp(type, list.items[i]) == 0) return true;
    }
    return false;
  }
  double number = 0.0;
  bool flag = false;
  return !protocol::settingNumber(object, "type", &number) &&
         !protocol::settingBool(object, "type", &flag);
}

/// Telemetry values with 6 decimals, as FakeDevice sends them (shorter lines).
double round6(double x) {
  const double r = round(x * 1e6) / 1e6;
  return isfinite(r) ? r : x;
}

}  // namespace

bool faultFromCode(const char* code, Fault* out) {
  const Fault all[] = {Fault::Watchdog,    Fault::Limit,    Fault::FollowingError,
                       Fault::Encoder,     Fault::Overcurrent, Fault::Overtemp,
                       Fault::Undervoltage, Fault::Estop};
  for (Fault f : all) {
    if (code != nullptr && strcmp(code, faultCode(f)) == 0) {
      *out = f;
      return true;
    }
  }
  return false;
}

// ---- Set-up -------------------------------------------------------------------------

RoboSimDevice::RoboSimDevice(const char* name, const char* board, const char* fw)
    : name_(name), board_name_(board), fw_(fw), features_{kDefaultFeatures, 1} {}

bool RoboSimDevice::addChannel(Channel& channel, const ChannelInfo& info) {
  if (begun_ || count_ == kMaxChannels || !fitsOneLine(count_ + 1)) return false;
  channels_[count_].channel = &channel;
  channels_[count_].info = info;
  protocol::ChannelCapabilities& c = caps_[count_];
  c.ch = static_cast<uint8_t>(count_);
  c.motor = info.motor;
  c.encoder = info.encoder;
  c.control = info.control;
  c.telemetry = info.telemetry;
  c.telemetry_count = info.telemetry_count;
  c.max_rate_hz = info.max_rate_hz;
  ++count_;
  return true;
}

void RoboSimDevice::setWatchdogMs(uint32_t ms) {
  if (!begun_ && ms > 0) watchdog_ms_ = ms;
}

void RoboSimDevice::setMaxTelemetryHz(uint32_t hz) {
  if (!begun_ && hz > 0) max_telemetry_hz_ = hz;
}

void RoboSimDevice::setFeatures(protocol::StringList features) {
  if (!begun_) features_ = features;
}

bool RoboSimDevice::begin(ITransport& transport, IBoard& board) {
  if (begun_ || count_ == 0) return false;
  transport_ = &transport;
  board_ = &board;
  {
    BoardLock lock(board);
    for (size_t i = 0; i < count_; ++i) channels_[i].channel->begin();
  }
  t0_ = now_ = board.micros();
  begun_ = true;
  return true;
}

// STATUS and TELEMETRY must fit one line (§5): check the worst case, like FakeDevice.
bool RoboSimDevice::fitsOneLine(size_t channels) {
  if (channels > kMaxChannels) return false;
  protocol::Json0Encoder probe(0xFFFF);
  protocol::ChannelStatus worst[kMaxChannels];
  for (size_t i = 0; i < channels; ++i) worst[i] = {true, "FOLLOWING_ERROR", true};
  protocol::Status status = {};
  status.re = 0xFFFF;
  status.state = DeviceState::Estop;
  status.channels = worst;
  status.channel_count = static_cast<uint8_t>(channels);
  status.uptime_ms = 1000000000000ull;
  status.has_vbus = true;
  status.vbus = -123.456789;
  if (probe.status(status) == 0) return false;
  for (double& v : telemetry_values_) v = -123.456789;
  protocol::Telemetry t = {};
  t.t_us = 1000000000000000ull;
  t.values = telemetry_values_;
  t.rows = static_cast<uint8_t>(channels);
  t.cols = 5;
  probe.sequence().reset(0xFFFF);
  return probe.telemetry(t) != 0;
}

// ---- Running ------------------------------------------------------------------------

void RoboSimDevice::poll() {
  if (!begun_) return;
  now_ = board_->micros();
  checkEstop();  // first, so ENABLE and CLEAR_FAULT below see the input as it is now
  readInput();
  handleQueued();
  reportChannelFaults();
  checkWatchdog();
  sendTelemetry();
}

void RoboSimDevice::controlTick(float dt) {
  if (!begun_) return;
  BoardLock lock(*board_);
  for (size_t i = 0; i < count_; ++i) channels_[i].channel->update(dt);
}

uint64_t RoboSimDevice::uptimeUs() const { return now_ - t0_; }

DeviceState RoboSimDevice::state() {
  if (!begun_) return DeviceState::Idle;
  BoardLock lock(*board_);
  return stateLocked();
}

DeviceState RoboSimDevice::stateLocked() const {
  if (estop_) return DeviceState::Estop;
  bool enabled = false;
  for (size_t i = 0; i < count_; ++i) {
    if (channels_[i].channel->fault() != Fault::None) return DeviceState::Fault;
    enabled = enabled || channels_[i].channel->enabled();
  }
  return enabled ? DeviceState::Enabled : DeviceState::Idle;
}

// ---- Receive ------------------------------------------------------------------------

void RoboSimDevice::readInput() {
  size_t total = 0;
  int ready = transport_->available();
  while (ready > 0 && total < kMaxBytesPerPoll) {
    for (; ready > 0 && total < kMaxBytesPerPoll; --ready, ++total) {
      const int byte = transport_->read();
      if (byte < 0) return;
      switch (decoder_.feed(static_cast<uint8_t>(byte))) {
        case protocol::DecodeEvent::Message:
          onMessage(decoder_.message());
          break;
        case protocol::DecodeEvent::Dropped:
          onDropped(decoder_.dropped());
          break;
        case protocol::DecodeEvent::Debug:  // a host doesn't send debug lines: ignored
        case protocol::DecodeEvent::None:
          break;
      }
    }
    ready = transport_->available();
  }
}

void RoboSimDevice::onMessage(const HostMessage& m) {
  ++stats_.received;
  last_rx_ = now_;
  watchdog_armed_ = true;  // armed by the first valid message, re-armed by each (§5)
  if (m.type == HostType::Stop) {
    onStop(m);  // ahead of everything queued (§5)
  } else {
    enqueue(m);
  }
}

void RoboSimDevice::onDropped(const DroppedLine& d) {
  // Bad framing, CRC or JSON gets no reply; neither does a line whose "s"
  // couldn't be read (§5, §6).
  if (!d.has_s) return;
  char msg[kMsgSize];
  switch (d.reason) {
    case DropReason::Version:
      sendNack(d.s, kUnsupportedVersion, text(msg, TEXT("this device speaks protocol 0")));
      break;
    case DropReason::UnknownType:
      formatText(msg, TEXT("unknown message type %s"), d.has_t ? d.t : "(not a string)");
      sendNack(d.s, kUnknownType, msg);
      break;
    case DropReason::Invalid:
      formatText(msg, TEXT("wrong or missing fields for %s"), d.has_t ? d.t : "this type");
      sendNack(d.s, kInvalid, msg);
      break;
    default:
      break;
  }
}

void RoboSimDevice::enqueue(const HostMessage& m) {
  if (queue_count_ == kQueueDepth) {
    // Full: handle the oldest now (it was next anyway) and read on, so a
    // STOP further on in the input still gets ahead of the rest.
    ++stats_.queue_full;
    handle(queue_[queue_head_]);
    queue_head_ = (queue_head_ + 1) % kQueueDepth;
    --queue_count_;
  }
  queue_[(queue_head_ + queue_count_) % kQueueDepth] = m;
  ++queue_count_;
}

void RoboSimDevice::handleQueued() {
  while (queue_count_ > 0) {
    const size_t head = queue_head_;
    queue_head_ = (queue_head_ + 1) % kQueueDepth;
    --queue_count_;
    handle(queue_[head]);  // no handler touches the queue (STOP is never queued)
  }
}

void RoboSimDevice::handle(const HostMessage& m) {
  switch (m.type) {
    case HostType::Hello:
      return onHello(m);
    case HostType::GetCapabilities:
      return onGetCapabilities(m);
    case HostType::GetStatus:
      return onGetStatus(m);
    case HostType::ConfigureJoint:
      return onConfigureJoint(m);
    case HostType::Enable:
      return onEnable(m);
    case HostType::Disable:
      return onDisable(m);
    case HostType::SetPosition:
      return onSetPosition(m);
    case HostType::SetVelocity:
      return onSetVelocity(m);
    case HostType::GetFeedback:
      return onGetFeedback(m);
    case HostType::SetTelemetry:
      return onSetTelemetry(m);
    case HostType::Heartbeat:
      return;  // no reply: it only re-arms the watchdog, which onMessage did
    case HostType::Stop:
      return onStop(m);
    case HostType::ClearFault:
      return onClearFault(m);
    case HostType::SetZero:
      return onSetZero(m);
  }
}

// ---- Handlers -----------------------------------------------------------------------

void RoboSimDevice::onHello(const HostMessage& m) {
  if (!m.hello.lists_protocol_0) {
    char msg[kMsgSize];
    sendNack(m.s, kUnsupportedVersion, text(msg, TEXT("this device speaks protocol 0")));
    return;
  }
  setTelemetry(0, nullptr, 0);  // a new session starts clean (§5)
  static const char* const kEncodings[] = {"json0"};
  protocol::HelloAck ack = {};
  ack.re = m.s;
  ack.device = name_;
  ack.board = board_name_;
  ack.fw = fw_;
  ack.protocol = protocol::kProtocolVersion;
  ack.uid = board_->uid();
  ack.channels = static_cast<uint16_t>(count_);
  ack.encodings = {kEncodings, 1};
  send(encoder_.helloAck(ack));
}

void RoboSimDevice::onGetCapabilities(const HostMessage& m) {
  protocol::Capabilities caps = {};
  caps.re = m.s;
  caps.channels = caps_;
  caps.channel_count = static_cast<uint8_t>(count_);
  caps.watchdog_ms = watchdog_ms_;
  caps.max_telemetry_hz = max_telemetry_hz_;
  caps.features = features_;
  // One line, or several with "more" (ADR-0009): same "re", each its own "s".
  size_t next = 0;
  while (next < count_) {
    const size_t n = encoder_.capabilities(caps, &next);
    if (n == 0) {  // one channel alone doesn't fit a line: a set-up mistake
      ++stats_.too_long;
      return;
    }
    send(n);
  }
}

void RoboSimDevice::onGetStatus(const HostMessage& m) {
  protocol::ChannelStatus rows[kMaxChannels];
  protocol::Status status = {};
  {
    BoardLock lock(*board_);
    for (size_t i = 0; i < count_; ++i) {
      const Channel& c = *channels_[i].channel;
      rows[i] = {c.enabled(), faultCode(c.fault()), c.homed()};
    }
    status.state = stateLocked();
  }
  status.re = m.s;
  status.channels = rows;
  status.channel_count = static_cast<uint8_t>(count_);
  status.uptime_ms = uptimeUs() / 1000;
  status.has_vbus = board_->vbus(&status.vbus);
  send(encoder_.status(status));
}

void RoboSimDevice::onConfigureJoint(const HostMessage& m) {
  const protocol::ConfigureJointMessage& cj = m.configure_joint;
  if (!validChannel(m.s, cj.ch)) return;
  char msg[kMsgSize];
  const Slot& slot = channels_[cj.ch];

  Limits limits;  // kept in double: motion is checked against them before narrowing
  limits.min = cj.limits.min;
  limits.max = cj.limits.max;
  limits.vel = cj.limits.vel;
  limits.acc = cj.limits.acc;
  PidGains gains;
  if (cj.has_pid) {
    gains.kp = static_cast<float>(cj.pid.kp);
    gains.ki = static_cast<float>(cj.pid.ki);
    gains.kd = static_cast<float>(cj.pid.kd);
    gains.i_max = cj.pid.has_i_max ? static_cast<float>(cj.pid.i_max) : INFINITY;
  }
  const StopMode stop_mode = toChannelMode(cj.stop_mode);

  const char* refused = nullptr;
  {
    BoardLock lock(*board_);
    Channel& c = *slot.channel;
    const unsigned ch = cj.ch;
    if (c.enabled()) {
      refused = formatText(msg, TEXT("disable channel %u before configuring it"), ch);
    } else if (!typeSupported(cj.motor(), slot.info.motor)) {
      refused = formatText(msg, TEXT("channel %u doesn't support this motor type"), ch);
    } else if (!typeSupported(cj.encoder(), slot.info.encoder)) {
      refused = formatText(msg, TEXT("channel %u doesn't support this encoder type"), ch);
    } else if (!limits.valid() || (cj.has_pid && !gains.valid())) {
      refused = text(msg, TEXT("limits or gains out of range"));
    } else if (slot.info.settings != nullptr &&
               !slot.info.settings->configure(cj.motor(), cj.encoder())) {
      refused = formatText(msg, TEXT("channel %u's drivers refused these settings"), ch);
    } else {
      const Result r = cj.has_pid ? c.configure(limits, gains, stop_mode)
                                  : c.configure(limits, stop_mode);
      if (r != Result::Ok) refused = text(msg, TEXT("invalid configuration"));
    }
  }
  if (refused != nullptr) {
    sendNack(m.s, kConfig, refused);
  } else {
    sendAck(m.s);
  }
}

void RoboSimDevice::onEnable(const HostMessage& m) {
  const OptionalChannel& target = m.enable;
  if (!validChannel(m.s, target)) return;
  if (estop_) {
    char msg[kMsgSize];
    sendNack(m.s, kEstop, text(msg, TEXT("the E-stop input is active")));
    return;
  }
  const size_t first = target.present ? target.ch : 0;
  const size_t last = target.present ? target.ch + 1u : count_;
  Fault fault = Fault::None;
  size_t faulted = 0;
  {
    BoardLock lock(*board_);
    // All or nothing: refuse if any of them has a latched fault (FakeDevice).
    for (size_t i = first; i < last && fault == Fault::None; ++i) {
      fault = channels_[i].channel->fault();
      faulted = i;
    }
    if (fault == Fault::None) {
      for (size_t i = first; i < last; ++i) channels_[i].channel->enable();
    }
  }
  if (fault != Fault::None) {
    char msg[kMsgSize];
    formatText(msg, TEXT("channel %u has a %s fault: CLEAR_FAULT first"),
               static_cast<unsigned>(faulted), faultCode(fault));
    sendNack(m.s, faultCode(fault), msg);
    return;
  }
  sendAck(m.s);
}

void RoboSimDevice::onDisable(const HostMessage& m) {
  const OptionalChannel& target = m.disable;
  if (!validChannel(m.s, target)) return;
  {
    BoardLock lock(*board_);
    for (size_t i = 0; i < count_; ++i) {
      if (!target.present || target.ch == i) channels_[i].channel->disable();
    }
  }
  sendAck(m.s);
}

void RoboSimDevice::onSetPosition(const HostMessage& m) {
  const protocol::SetPositionMessage& sp = m.set_position;
  const bool reply = sp.wantsAck();  // "ack": false: neither ACK nor NACK (§5)
  if (sp.ch >= count_) {
    if (reply) validChannel(m.s, sp.ch);
    return;
  }
  Result r;
  Fault fault;
  {
    BoardLock lock(*board_);
    Channel& c = *channels_[sp.ch].channel;
    // Doubles, as decoded: the channel checks the limits before it narrows.
    r = c.setPosition(sp.pos, sp.has_vel_max ? sp.vel_max : static_cast<double>(INFINITY));
    fault = c.fault();
  }
  if (reply) sendResult(m.s, r, sp.ch, fault, TEXT("the target is outside the channel's limits"));
}

void RoboSimDevice::onSetVelocity(const HostMessage& m) {
  const protocol::SetVelocityMessage& sv = m.set_velocity;
  const bool reply = sv.wantsAck();
  if (sv.ch >= count_) {
    if (reply) validChannel(m.s, sv.ch);
    return;
  }
  Result r;
  Fault fault;
  {
    BoardLock lock(*board_);
    Channel& c = *channels_[sv.ch].channel;
    r = c.setVelocity(sv.vel);
    fault = c.fault();
  }
  if (reply) sendResult(m.s, r, sv.ch, fault, TEXT("the speed is over the channel's limit"));
}

void RoboSimDevice::onGetFeedback(const HostMessage& m) {
  const OptionalChannel& target = m.get_feedback;
  if (!validChannel(m.s, target)) return;
  protocol::Feedback rows[kMaxChannels];
  size_t n = 0;
  const uint64_t t_us = uptimeUs();
  {
    BoardLock lock(*board_);
    for (size_t i = 0; i < count_; ++i) {
      if (target.present && target.ch != i) continue;
      const Channel& c = *channels_[i].channel;
      protocol::Feedback& f = rows[n++];
      f = {};
      f.has_re = true;
      f.re = m.s;
      f.ch = static_cast<uint8_t>(i);
      f.pos = c.position();
      f.vel = c.velocity();
      f.has_cur = true;
      f.cur = c.current();
      f.t_us = t_us;
    }
  }
  for (size_t i = 0; i < n; ++i) send(encoder_.feedback(rows[i]));
}

void RoboSimDevice::onSetTelemetry(const HostMessage& m) {
  const protocol::SetTelemetryMessage& st = m.set_telemetry;
  char msg[kMsgSize];
  if (st.rate_hz > max_telemetry_hz_) {
    formatText(msg, TEXT("%lu Hz is over this device's %lu Hz"),
               static_cast<unsigned long>(st.rate_hz),
               static_cast<unsigned long>(max_telemetry_hz_));
    sendNack(m.s, kConfig, msg);
    return;
  }
  if (st.field_count > kMaxTelemetryFields) {
    formatText(msg, TEXT("at most %u telemetry fields"),
               static_cast<unsigned>(kMaxTelemetryFields));
    sendNack(m.s, kConfig, msg);
    return;
  }
  setTelemetry(st.rate_hz, st.fields, st.field_count);
  sendAck(m.s);
}

void RoboSimDevice::onStop(const HostMessage& m) {
  const protocol::StopMessage& st = m.stop;
  if (!validChannel(m.s, st.ch)) return;
  {
    BoardLock lock(*board_);
    for (size_t i = 0; i < count_; ++i) {
      if (!st.ch.present || st.ch.ch == i) channels_[i].channel->stop(toChannelMode(st.mode));
    }
  }
  sendAck(m.s);
  // Queued motion for the stopped channels was sent before the STOP: carrying
  // it out would restart the motion. Drop it, answer NACK STOPPED (§5).
  size_t kept = 0;
  char msg[kMsgSize];
  for (size_t i = 0; i < queue_count_; ++i) {
    HostMessage& q = queue_[(queue_head_ + i) % kQueueDepth];
    if (isMotionFor(q, !st.ch.present, st.ch.ch)) {
      if (wantsReply(q)) sendNack(q.s, kStopped, text(msg, TEXT("discarded by STOP")));
      continue;
    }
    if (kept != i) queue_[(queue_head_ + kept) % kQueueDepth] = q;
    ++kept;
  }
  queue_count_ = kept;
}

void RoboSimDevice::onClearFault(const HostMessage& m) {
  const OptionalChannel& target = m.clear_fault;
  if (!validChannel(m.s, target)) return;
  if (estop_) {
    char msg[kMsgSize];
    sendNack(m.s, kEstop, text(msg, TEXT("release the E-stop before clearing the fault")));
    return;
  }
  {
    BoardLock lock(*board_);
    for (size_t i = 0; i < count_; ++i) {
      if (!target.present || target.ch == i) channels_[i].channel->clearFault();
    }
  }
  sendAck(m.s);
}

void RoboSimDevice::onSetZero(const HostMessage& m) {
  const protocol::SetZeroMessage& sz = m.set_zero;
  if (!validChannel(m.s, sz.ch)) return;
  Result r;
  {
    BoardLock lock(*board_);
    r = channels_[sz.ch].channel->setZero(static_cast<float>(sz.pos));
  }
  sendResult(m.s, r, sz.ch, Fault::None, TEXT(""));
}

// ---- Periodic work ------------------------------------------------------------------

void RoboSimDevice::checkEstop() {
  const bool active = board_->estopActive();
  if (active && !estop_) {
    estop_ = true;
    // Disable all, latch until released + CLEAR_FAULT (§6).
    char msg[kMsgSize];
    raiseDeviceFault(Fault::Estop, -1, false, text(msg, faultText(Fault::Estop)));
  } else if (!active) {
    estop_ = false;
  }
}

void RoboSimDevice::reportChannelFaults() {
  Fault codes[kMaxChannels];
  uint8_t chans[kMaxChannels];
  size_t n;
  {
    BoardLock lock(*board_);
    n = takeNewFaults(codes, chans);
  }
  sendFaults(codes, chans, n);
}

void RoboSimDevice::checkWatchdog() {
  if (!watchdog_armed_ || now_ - last_rx_ < static_cast<uint64_t>(watchdog_ms_) * 1000u) return;
  // Silent for watchdog_ms: stop_mode on each enabled channel and latch
  // WATCHDOG (SAFETY.md rules 1 and 4), telemetry off, FAULT once (§5).
  watchdog_armed_ = false;  // until the next valid message
  ++stats_.watchdog;
  setTelemetry(0, nullptr, 0);
  char msg[kMsgSize];
  formatText(msg, TEXT("no message for %lu ms"), static_cast<unsigned long>(watchdog_ms_));
  raiseDeviceFault(Fault::Watchdog, -1, true, msg);
}

void RoboSimDevice::setTelemetry(uint32_t rate_hz, const TelemetryField* fields, uint8_t count) {
  telemetry_hz_ = rate_hz;
  telemetry_field_count_ = rate_hz == 0 ? 0 : count;
  for (uint8_t i = 0; i < telemetry_field_count_; ++i) telemetry_fields_[i] = fields[i];
  telemetry_start_ = now_;
  telemetry_n_ = 0;
}

void RoboSimDevice::sendTelemetry() {
  if (telemetry_hz_ == 0) return;
  // Frame n is due at start + n / rate: no drift from rounding the period.
  const uint64_t due = telemetry_start_ + (telemetry_n_ + 1) * 1000000ull / telemetry_hz_;
  if (now_ < due) return;
  const uint8_t cols = telemetry_field_count_;
  {
    BoardLock lock(*board_);
    for (size_t row = 0; row < count_; ++row) {
      const Channel& c = *channels_[row].channel;
      for (uint8_t col = 0; col < cols; ++col) {
        double v = 0.0;
        switch (telemetry_fields_[col]) {
          case TelemetryField::Pos:
            v = c.position();
            break;
          case TelemetryField::Vel:
            v = c.velocity();
            break;
          case TelemetryField::Cur:
            v = c.current();
            break;
          case TelemetryField::Err:
            v = c.error();
            break;
          case TelemetryField::Out:
            v = c.output();
            break;
        }
        telemetry_values_[row * cols + col] = round6(v);
      }
    }
  }
  protocol::Telemetry t = {};
  t.t_us = uptimeUs();
  t.values = telemetry_values_;
  t.rows = static_cast<uint8_t>(count_);
  t.cols = cols;
  const size_t n = encoder_.telemetry(t);
  send(n);
  if (n != 0) ++stats_.telemetry;
  ++telemetry_n_;
  const uint64_t period = 1000000ull / telemetry_hz_;
  if (now_ - due > period) {  // fell behind: don't burst to catch up (FakeDevice)
    telemetry_start_ = now_;
    telemetry_n_ = 0;
  }
}

// ---- Faults -------------------------------------------------------------------------

size_t RoboSimDevice::takeNewFaults(Fault* codes, uint8_t* chans) {
  size_t n = 0;
  for (size_t i = 0; i < count_; ++i) {
    Fault code;
    if (channels_[i].channel->takeNewFault(code)) {
      codes[n] = code;
      chans[n] = static_cast<uint8_t>(i);
      ++n;
    }
  }
  return n;
}

void RoboSimDevice::sendFaults(const Fault* codes, const uint8_t* chans, size_t n) {
  char msg[kMsgSize];
  for (size_t i = 0; i < n; ++i) {
    sendFault(true, chans[i], faultCode(codes[i]), text(msg, faultText(codes[i])));
  }
}

void RoboSimDevice::raiseDeviceFault(Fault code, int ch, bool enabled_only, const char* msg) {
  Fault codes[kMaxChannels];
  uint8_t chans[kMaxChannels];
  size_t n;
  {
    BoardLock lock(*board_);
    n = takeNewFaults(codes, chans);  // earlier faults are reported first, as themselves
    for (size_t i = 0; i < count_; ++i) {
      if (ch >= 0 && static_cast<size_t>(ch) != i) continue;
      Channel& c = *channels_[i].channel;
      if (enabled_only && !c.enabled()) continue;
      c.raiseFault(code);  // keeps an earlier latched code; does the action anyway
      Fault ignored;
      c.takeNewFault(ignored);  // reported below, once, by the device
    }
  }
  sendFaults(codes, chans, n);
  sendFault(ch >= 0, static_cast<uint8_t>(ch >= 0 ? ch : 0), faultCode(code), msg);
}

bool RoboSimDevice::injectFault(Fault code, int ch, const char* msg) {
  if (!begun_ || code == Fault::None || code == Fault::Estop) return false;
  if (ch >= 0 && static_cast<size_t>(ch) >= count_) return false;
  char buffer[kMsgSize];
  raiseDeviceFault(code, ch, false,
                   msg != nullptr ? msg : text(buffer, TEXT("injected by a test")));
  return true;
}

// ---- Replies ------------------------------------------------------------------------

bool RoboSimDevice::validChannel(uint16_t re, uint8_t ch) {
  if (ch < count_) return true;
  char msg[kMsgSize];
  formatText(msg, TEXT("no channel %u: this device has %u"), static_cast<unsigned>(ch),
             static_cast<unsigned>(count_));
  sendNack(re, kConfig, msg);
  return false;
}

bool RoboSimDevice::validChannel(uint16_t re, const OptionalChannel& ch) {
  return !ch.present || validChannel(re, ch.ch);
}

void RoboSimDevice::sendResult(uint16_t re, Result r, size_t ch, Fault fault,
                               const char* limit_msg) {
  char msg[kMsgSize];
  const unsigned c = static_cast<unsigned>(ch);
  switch (r) {
    case Result::Ok:
      sendAck(re);
      return;
    case Result::NotEnabled:
      sendNack(re, kNotEnabled, formatText(msg, TEXT("channel %u isn't enabled"), c));
      return;
    case Result::Limit:
      sendNack(re, "LIMIT", text(msg, limit_msg));
      return;
    case Result::Config:
      sendNack(re, kConfig, text(msg, TEXT("invalid configuration")));
      return;
    case Result::Invalid:
      sendNack(re, kInvalid, text(msg, TEXT("not a finite number")));
      return;
    case Result::Faulted: {
      const char* code = faultCode(fault);
      if (code == nullptr) code = kConfig;  // can't happen: Faulted means a fault is latched
      sendNack(re, code, formatText(msg, TEXT("channel %u has a %s fault"), c, code));
      return;
    }
  }
}

void RoboSimDevice::sendAck(uint16_t re) { send(encoder_.ack(re)); }

void RoboSimDevice::sendNack(uint16_t re, const char* code, const char* msg) {
  send(encoder_.nack(re, code, msg));
}

void RoboSimDevice::sendFault(bool has_ch, uint8_t ch, const char* code, const char* msg) {
  protocol::Fault f = {};
  f.has_ch = has_ch;
  f.ch = ch;
  f.code = code;
  f.msg = msg;
  send(encoder_.fault(f));
}

void RoboSimDevice::send(size_t length) {
  if (length == 0) {  // didn't fit 512 bytes (or held a NaN): nothing was built
    ++stats_.too_long;
    return;
  }
  const size_t written =
      transport_->write(reinterpret_cast<const uint8_t*>(encoder_.line()), length);
  if (written == length) {
    ++stats_.sent;
  } else {
    ++stats_.write_errors;
  }
}

}  // namespace robosim
