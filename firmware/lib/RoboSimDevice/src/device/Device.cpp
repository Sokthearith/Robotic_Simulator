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
const char* const kPidTuning = "pid_tuning";
#if ROBOSIM_DUAL_ENCODER
const char* const kDualEncoder = "dual_encoder";
#endif
#if ROBOSIM_GET_GAINS
const char* const kGetGains = "get_gains";
#endif
#if ROBOSIM_TEST_MOVE
const char* const kTestMove = "test_move";
#endif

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
ROBOSIM_NO_SWITCH_TABLE const char* faultText(Fault code) {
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
    case Fault::Driver:
      return TEXT("the motor driver reports an error or stopped answering");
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
    case HostType::TestMove:
      return all || q.test_move.ch == ch;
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

bool listHas(const protocol::StringList& list, const char* item) {
  for (uint8_t i = 0; i < list.count; ++i) {
    if (strcmp(list.items[i], item) == 0) return true;
  }
  return false;
}

/// `info.gains` follows ChannelInfo's rules: at most kMaxGains names, each
/// 1 to kMaxGainName bytes, no repeats (a SET_GAINS name can then always be
/// told apart from them).
bool validGains(const protocol::StringList& gains) {
  if (gains.count > protocol::kMaxGains || (gains.count > 0 && gains.items == nullptr)) {
    return false;
  }
  for (uint8_t i = 0; i < gains.count; ++i) {
    const char* name = gains.items[i];
    if (name == nullptr || name[0] == '\0' || strlen(name) > protocol::kMaxGainName) return false;
    for (uint8_t k = 0; k < i; ++k) {
      if (strcmp(gains.items[k], name) == 0) return false;
    }
  }
  return true;
}

/// The channel's name a SET_GAINS entry means, or nullptr when it has none.
const char* gainName(const protocol::StringList& gains, const protocol::GainEntry& entry) {
  if (entry.cut) return nullptr;
  for (uint8_t i = 0; i < gains.count; ++i) {
    const char* name = gains.items[i];
    if (strlen(name) == entry.name_len && memcmp(name, entry.name, entry.name_len) == 0) {
      return name;
    }
  }
  return nullptr;
}

/// Signal and TelemetryField list the values in the same order.
Signal signalOf(TelemetryField f) { return static_cast<Signal>(f); }
static_assert(static_cast<int>(Signal::Position) == static_cast<int>(TelemetryField::Pos) &&
                  static_cast<int>(Signal::Velocity) == static_cast<int>(TelemetryField::Vel) &&
                  static_cast<int>(Signal::Current) == static_cast<int>(TelemetryField::Cur) &&
                  static_cast<int>(Signal::Error) == static_cast<int>(TelemetryField::Err) &&
                  static_cast<int>(Signal::Output) == static_cast<int>(TelemetryField::Out) &&
                  static_cast<int>(Signal::Position2) == static_cast<int>(TelemetryField::Pos2),
              "Signal and TelemetryField must list the values in the same order");

/// Telemetry values with 6 decimals, as FakeDevice sends them (shorter lines).
double round6(double x) {
  const double r = round(x * 1e6) / 1e6;
  return isfinite(r) ? r : x;
}

}  // namespace

bool faultFromCode(const char* code, Fault* out) {
  const Fault all[] = {Fault::Watchdog,     Fault::Limit,       Fault::FollowingError,
                       Fault::Encoder,      Fault::Overcurrent, Fault::Overtemp,
                       Fault::Undervoltage, Fault::Estop,       Fault::Driver};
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

bool RoboSimDevice::addChannel(IChannel& channel, const ChannelInfo& info) {
  if (begun_ || count_ == kMaxChannels || !validGains(info.gains) || !fitsOneLine(count_ + 1)) {
    return false;
  }
  channels_[count_].channel = &channel;
  channels_[count_].info = info;
  if (info.gains.count == 0) channels_[count_].info.gains = {nullptr, 0};  // no `gains`
#if ROBOSIM_DUAL_ENCODER
  if (info.encoder2.count == 0) channels_[count_].info.encoder2 = {nullptr, 0};  // no `encoder2`
#endif
  ++count_;
  return true;
}

bool RoboSimDevice::pidTuning() const {
  if (listHas(features_, kPidTuning)) return true;
  for (size_t i = 0; i < count_; ++i) {
    if (channels_[i].info.gains.count > 0) return true;
  }
  return false;
}

bool RoboSimDevice::dualEncoder() const {
#if ROBOSIM_DUAL_ENCODER
  if (listHas(features_, kDualEncoder)) return true;
  for (size_t i = 0; i < count_; ++i) {
    if (channels_[i].info.encoder2.count > 0) return true;
  }
#endif
  return false;
}

bool RoboSimDevice::hasFeature(const char* feature) const { return listHas(features_, feature); }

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
  clients_ = static_cast<uint8_t>(transport.clients());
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
  reportTestMoves();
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
    const ChannelState st = channels_[i].channel->state();
    if (st.fault != Fault::None) return DeviceState::Fault;
    enabled = enabled || st.enabled;
  }
  return enabled ? DeviceState::Enabled : DeviceState::Idle;
}

// ---- Receive ------------------------------------------------------------------------

void RoboSimDevice::readInput() {
  size_t total = 0;
  int ready = transport_->available();
  checkNewClient();  // available() accepts new TCP clients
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
    checkNewClient();
  }
}

void RoboSimDevice::onMessage(const HostMessage& m) {
  ++stats_.received;
  last_rx_ = now_;
  watchdog_armed_ = true;  // armed by the first valid message, re-armed by each (§5)
  if (m.type == HostType::Stop) {
    onStop(m);  // ahead of everything queued (§5)
  } else if (m.type == HostType::SetEncoding) {
    // In order, but now: the bytes after it may already be in the new encoding
    // (§8 "Switching"), so they must be read in it.
    handleQueued();
    onSetEncoding(m);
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
    case HostType::SetGains:
      return onSetGains(m);
    case HostType::SetEncoding:
      return onSetEncoding(m);  // not queued (onMessage); here for completeness
    case HostType::GetGains:
      return onGetGains(m);
    case HostType::TestMove:
      return onTestMove(m);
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
  // On the stack, not static: 4 bytes less of the Mega's static RAM.
#if ROBOSIM_BIN1
  const char* const kEncodings[] = {"json0", "bin1"};
#else
  const char* const kEncodings[] = {"json0"};
#endif
  protocol::HelloAck ack = {};
  ack.re = m.s;
  ack.device = name_;
  ack.board = board_name_;
  ack.fw = fw_;
  ack.protocol = protocol::kProtocolVersion;
  ack.uid = board_->uid();
  ack.channels = static_cast<uint16_t>(count_);
  ack.encodings = {kEncodings, static_cast<uint8_t>(sizeof(kEncodings) / sizeof(kEncodings[0]))};
  send(encoder_.helloAck(ack));
}

void RoboSimDevice::onGetCapabilities(const HostMessage& m) {
  // Built here from the ChannelInfo, not kept: RAM is tight on small boards.
  protocol::ChannelCapabilities rows[kMaxChannels];
  for (size_t i = 0; i < count_; ++i) {
    const ChannelInfo& info = channels_[i].info;
    protocol::ChannelCapabilities& c = rows[i];
    c.ch = static_cast<uint8_t>(i);
    c.motor = info.motor;
    c.encoder = info.encoder;
    c.control = info.control;
    c.telemetry = info.telemetry;
    c.telemetry_count = info.telemetry_count;
    c.max_rate_hz = info.max_rate_hz;
    c.gains = info.gains;  // items nullptr when it has none: left out
#if ROBOSIM_DUAL_ENCODER
    c.encoder2 = info.encoder2;  // the same
#endif
  }
  // `features`, with "pid_tuning" added when a channel lists gains (§4), and
  // "dual_encoder" when one lists encoder2 (Phase 7).
  const char* features[kMaxFeatures];
  uint8_t n_features = 0;
  for (uint8_t i = 0; i < features_.count && n_features < kMaxFeatures; ++i) {
    features[n_features++] = features_.items[i];
  }
  if (pidTuning() && !listHas(features_, kPidTuning) && n_features < kMaxFeatures) {
    features[n_features++] = kPidTuning;
  }
#if ROBOSIM_DUAL_ENCODER
  if (dualEncoder() && !listHas(features_, kDualEncoder) && n_features < kMaxFeatures) {
    features[n_features++] = kDualEncoder;
  }
#endif
  const protocol::StringList feature_list = {features, n_features};
  protocol::Capabilities caps = {};
  caps.re = m.s;
  caps.channels = rows;
  caps.channel_count = static_cast<uint8_t>(count_);
  caps.watchdog_ms = watchdog_ms_;
  caps.max_telemetry_hz = max_telemetry_hz_;
  caps.features = feature_list;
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
      const ChannelState st = channels_[i].channel->state();
      rows[i] = {st.enabled, faultCode(st.fault), st.homed};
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
  const unsigned ch = cj.ch;

  const char* refused = nullptr;
#if ROBOSIM_DUAL_ENCODER || ROBOSIM_TEST_MOVE
  // Phase 7's fields: checked here, before anything is applied.
  JointExtras extras;
  bool not_supported = false;
#if ROBOSIM_DUAL_ENCODER
  if (cj.has_encoder2) {
    extras.encoder2 = true;
    const char* e2 = cj.encoder2();
    double ratio = 1.0;
    bool invert = false;
    if (slot.info.encoder2.count == 0) {
      refused = formatText(msg, TEXT("channel %u has no joint encoder (encoder2)"), ch);
    } else if (!typeSupported(e2, slot.info.encoder2)) {
      refused = formatText(msg, TEXT("channel %u doesn't support this encoder2 type"), ch);
    } else if ((protocol::hasSetting(e2, "ratio") && !protocol::settingNumber(e2, "ratio", &ratio)) ||
               ratio == 0.0 || !isfinite(static_cast<float>(ratio)) ||
               (protocol::hasSetting(e2, "invert") && !protocol::settingBool(e2, "invert", &invert))) {
      refused = text(msg, TEXT("encoder2: ratio must be a number other than 0, invert true or false"));
    }
    extras.ratio2 = static_cast<float>(invert ? -ratio : ratio);
  }
  if (refused == nullptr && cj.pid_source == protocol::PidSourceField::Joint) {
    if (!cj.has_encoder2) {
      refused = text(msg, TEXT("pid_source joint needs encoder2"));
    }
    extras.pid_source = PidSource::Joint;
  }
#endif
#if ROBOSIM_TEST_MOVE
  if (cj.has_test_move_max) {
    extras.test_move_max = static_cast<float>(cj.test_move_max);
    if (!isfinite(extras.test_move_max) || !(extras.test_move_max > 0.0f)) {
      refused = text(msg, TEXT("test_move_max out of range"));
    }
  }
#endif
#endif
  {
    BoardLock lock(*board_);
    IChannel& c = *slot.channel;
    if (refused != nullptr) {
      // a Phase 7 field, above
    } else if (c.state().enabled) {
      refused = formatText(msg, TEXT("disable channel %u before configuring it"), ch);
    } else if (!typeSupported(cj.motor(), slot.info.motor)) {
      refused = formatText(msg, TEXT("channel %u doesn't support this motor type"), ch);
    } else if (!typeSupported(cj.encoder(), slot.info.encoder)) {
      refused = formatText(msg, TEXT("channel %u doesn't support this encoder type"), ch);
    } else if (!limits.valid() || (cj.has_pid && !gains.valid())) {
      refused = text(msg, TEXT("limits or gains out of range"));
    } else if (slot.info.settings != nullptr &&
               !slot.info.settings->configure(cj.motor(), cj.encoder())) {
      const char* why = slot.info.settings->refusal();
      refused = why != nullptr
                    ? formatText(msg, TEXT("channel %u: %s"), ch, why)
                    : formatText(msg, TEXT("channel %u's drivers refused these settings"), ch);
#if ROBOSIM_DUAL_ENCODER
    } else if (cj.has_encoder2 && slot.info.settings != nullptr &&
               !slot.info.settings->configureJointEncoder(cj.encoder2())) {
      const char* why = slot.info.settings->refusal();
      refused = why != nullptr ? formatText(msg, TEXT("channel %u: %s"), ch, why)
                               : formatText(msg, TEXT("channel %u refused this encoder2"), ch);
#endif
    } else {
#if ROBOSIM_DUAL_ENCODER || ROBOSIM_TEST_MOVE
      const Result extra = c.configureExtras(extras);
      if (extra == Result::NotSupported) {
        not_supported = true;
        refused = formatText(msg, TEXT("channel %u can't use encoder2 or pid_source this way"), ch);
      } else if (extra != Result::Ok) {
        refused = formatText(msg, TEXT("channel %u refused encoder2, pid_source or test_move_max"), ch);
      }
#endif
      if (refused == nullptr) {
        const Result r = c.configure(limits, cj.has_pid ? &gains : nullptr, stop_mode);
        if (r != Result::Ok) refused = text(msg, TEXT("invalid configuration"));
      }
    }
  }
  if (refused == nullptr) {
    sendAck(m.s);
    return;
  }
#if ROBOSIM_DUAL_ENCODER || ROBOSIM_TEST_MOVE
  if (not_supported) {
    char code[16];
    sendNack(m.s, text(code, TEXT("NOT_SUPPORTED")), refused);
    return;
  }
#endif
  sendNack(m.s, kConfig, refused);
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
  Result check = Result::Ok;
  char why[kMsgSize];
  why[0] = '\0';
  uint8_t skip = 0;  // bit i: channel i has no motor (encoder only): ENABLE leaves it
  static_assert(kMaxChannels <= 8, "skip is one byte");
  {
    BoardLock lock(*board_);
    for (size_t i = first; i < last; ++i) {
      if (!channels_[i].channel->state().has_motor) skip |= static_cast<uint8_t>(1u << i);
    }
    if (target.present && skip != 0) {
      check = Result::NoMotor;  // ENABLE for an encoder-only channel (Phase 7)
      faulted = target.ch;
    }
    // All or nothing: refuse if any of them has a latched fault (FakeDevice).
    for (size_t i = first; i < last && fault == Fault::None && check == Result::Ok; ++i) {
      if (skip & (1u << i)) continue;
      fault = channels_[i].channel->state().fault;
      faulted = i;
    }
    // Then the channels' own checks (an ODrive that doesn't answer, ...).
    for (size_t i = first; i < last && fault == Fault::None && check == Result::Ok; ++i) {
      if (skip & (1u << i)) continue;
      IChannel& c = *channels_[i].channel;
      check = c.checkEnable();
      if (check != Result::Ok) {
        faulted = i;
        fault = c.state().fault;  // Faulted: the one it just latched
        if (c.refusal() != nullptr) {
          formatText(why, TEXT("channel %u: %s"), static_cast<unsigned>(i), c.refusal());
        }
      }
    }
    if (fault == Fault::None && check == Result::Ok) {
      for (size_t i = first; i < last; ++i) {
        if (!(skip & (1u << i))) channels_[i].channel->enable();
      }
    }
  }
  if (check != Result::Ok && why[0] != '\0') {
    const char* code = fault != Fault::None ? faultCode(fault)
                       : check == Result::NotEnabled ? kNotEnabled
                       : check == Result::Invalid    ? kInvalid
                                                     : kConfig;
    sendNack(m.s, code, why);
    return;
  }
  if (check != Result::Ok && fault == Fault::None) {
    sendResult(m.s, check, faulted, fault, TEXT(""));
    return;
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
      if (!target.present || target.ch == i) channels_[i].channel->stop(StopMode::Disable);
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
    IChannel& c = *channels_[sp.ch].channel;
    // Doubles, as decoded: the channel checks the limits before it narrows.
    r = c.setPosition(sp.pos, sp.has_vel_max ? sp.vel_max : static_cast<double>(INFINITY));
    fault = c.state().fault;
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
    IChannel& c = *channels_[sv.ch].channel;
    r = c.setVelocity(sv.vel);
    fault = c.state().fault;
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
      const IChannel& c = *channels_[i].channel;
      protocol::Feedback& f = rows[n++];
      f = {};
      f.has_re = true;
      f.re = m.s;
      f.ch = static_cast<uint8_t>(i);
      f.pos = c.telemetry(Signal::Position);
      f.vel = c.telemetry(Signal::Velocity);
      f.has_cur = true;
      f.cur = c.telemetry(Signal::Current);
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

void RoboSimDevice::onSetGains(const HostMessage& m) {
  // ADR-0011, in FakeDevice's order: no pid_tuning, no such channel, no gains
  // on it, an unknown name, then a value the channel can't take.
  const protocol::SetGainsMessage& sg = m.set_gains;
  char msg[kMsgSize];
  if (!pidTuning()) {
    sendNack(m.s, kUnknownType, text(msg, TEXT("this device can't change gains (no pid_tuning)")));
    return;
  }
  if (!validChannel(m.s, sg.ch)) return;
  const protocol::StringList& names = channels_[sg.ch].info.gains;
  const unsigned ch = sg.ch;
  if (names.count == 0) {
    sendNack(m.s, kInvalid, formatText(msg, TEXT("channel %u has no gains to change"), ch));
    return;
  }
  GainSetting settings[protocol::kMaxGains];
  bool known = sg.total == sg.count;  // an entry past kMaxGains can't be one of its names
  for (uint8_t i = 0; i < sg.count && known; ++i) {
    settings[i].name = gainName(names, sg.gains[i]);
    settings[i].value = sg.gains[i].value;
    known = settings[i].name != nullptr;
  }
  if (!known) {
    // "unknown gain name: channel 0 takes kp, ki, kd, i_max", cut to fit.
    formatText(msg, TEXT("unknown gain name: channel %u takes "), ch);
    for (uint8_t i = 0; i < names.count; ++i) {
      if (i > 0) strncat(msg, ", ", kMsgSize - strlen(msg) - 1);
      strncat(msg, names.items[i], kMsgSize - strlen(msg) - 1);
    }
    sendNack(m.s, kInvalid, msg);
    return;
  }
  Result r;
  {
    BoardLock lock(*board_);
    IChannel& c = *channels_[sg.ch].channel;
    r = c.setGains(settings, sg.count);
    if (r != Result::Ok && c.refusal() != nullptr) {
      formatText(msg, TEXT("channel %u: %s"), ch, c.refusal());
    } else if (r != Result::Ok) {
      formatText(msg, TEXT("channel %u can't take these gain values"), ch);
    }
  }
  if (r == Result::Ok) {
    sendAck(m.s);
  } else {
    sendNack(m.s, kInvalid, msg);
  }
}

void RoboSimDevice::onGetGains(const HostMessage& m) {
  // Phase 7 (ADR-0027): the channel's gains now, by its `gains` names.
  char msg[kMsgSize];
#if ROBOSIM_GET_GAINS
  if (!hasFeature(kGetGains)) {
    sendNack(m.s, kUnknownType, text(msg, TEXT("this device can't read gains (no get_gains)")));
    return;
  }
  const uint8_t ch = m.get_gains.ch;
  if (!validChannel(m.s, ch)) return;
  const protocol::StringList& names = channels_[ch].info.gains;
  if (names.count == 0) {
    sendNack(m.s, kInvalid,
             formatText(msg, TEXT("channel %u has no gains"), static_cast<unsigned>(ch)));
    return;
  }
  const char* kept[protocol::kMaxGains];
  double values[protocol::kMaxGains];
  uint8_t n = 0;
  {
    BoardLock lock(*board_);
    const IChannel& c = *channels_[ch].channel;
    for (uint8_t i = 0; i < names.count && n < protocol::kMaxGains; ++i) {
      float v = 0.0f;
      // A gain without a finite value (an unbounded i_max) is left out.
      if (c.gain(names.items[i], &v) && isfinite(v) && v >= 0.0f) {
        kept[n] = names.items[i];
        values[n] = v;
        ++n;
      }
    }
  }
  protocol::Gains g = {};
  g.re = m.s;
  g.ch = ch;
  g.names = kept;
  g.values = values;
  g.count = n;
  send(encoder_.gains(g));
#else
  sendNack(m.s, kUnknownType, text(msg, TEXT("unknown message type GET_GAINS")));
#endif
}

void RoboSimDevice::onTestMove(const HostMessage& m) {
  // Phase 7 (ADR-0029): ACK when it starts, TEST_MOVE_DONE when it ends.
  char msg[kMsgSize];
#if ROBOSIM_TEST_MOVE
  if (!hasFeature(kTestMove)) {
    sendNack(m.s, kUnknownType, text(msg, TEXT("this device can't do TEST_MOVE (no test_move)")));
    return;
  }
  const protocol::TestMoveMessage& tm = m.test_move;
  if (!validChannel(m.s, tm.ch)) return;
  if (estop_) {
    sendNack(m.s, kEstop, text(msg, TEXT("the E-stop input is active")));
    return;
  }
  Result r;
  Fault fault;
  {
    BoardLock lock(*board_);
    IChannel& c = *channels_[tm.ch].channel;
    r = c.testMove(tm.travel, static_cast<float>(tm.duty), tm.timeout_ms);
    fault = c.state().fault;
  }
  if (r == Result::Config) {
    sendNack(m.s, kConfig,
             formatText(msg, TEXT("channel %u: disable it, and set test_move_max first"),
                        static_cast<unsigned>(tm.ch)));
    return;
  }
  sendResult(m.s, r, tm.ch, fault, TEXT("|travel| is over the channel's test_move_max"));
#else
  sendNack(m.s, kUnknownType, text(msg, TEXT("unknown message type TEST_MOVE")));
#endif
}

void RoboSimDevice::reportTestMoves() {
#if ROBOSIM_TEST_MOVE
  protocol::TestMoveDone done[kMaxChannels];
  size_t n = 0;
  {
    BoardLock lock(*board_);
    for (size_t i = 0; i < count_; ++i) {
      TestMoveResult r;
      if (!channels_[i].channel->takeTestMoveDone(r)) continue;
      protocol::TestMoveDone& d = done[n++];
      d.ch = static_cast<uint8_t>(i);
      d.end = r.end == TestMoveEnd::Travel    ? protocol::TestMoveEnd::Travel
              : r.end == TestMoveEnd::Timeout ? protocol::TestMoveEnd::Timeout
                                              : protocol::TestMoveEnd::Stopped;
      d.moved = round6(r.moved);
      d.has_moved2 = r.has_moved2;
      d.moved2 = round6(r.moved2);
      d.ms = r.ms;
    }
  }
  for (size_t i = 0; i < n; ++i) send(encoder_.testMoveDone(done[i]));
#endif
}

void RoboSimDevice::onSetEncoding(const HostMessage& m) {
  // ADR-0020: ACK in the encoding in use, then both sides use the new one.
  const protocol::SetEncodingMessage& se = m.set_encoding;
  auto is = [&](const char* name) {
    return !se.cut && se.encoding_len == strlen(name) && memcmp(se.encoding, name, se.encoding_len) == 0;
  };
  protocol::Encoding to = protocol::Encoding::Json0;
  bool known = is("json0");
#if ROBOSIM_BIN1
  if (is("bin1")) {
    to = protocol::Encoding::Bin1;
    known = true;
  }
#define ROBOSIM_SPOKEN "json0, bin1"
#else
#define ROBOSIM_SPOKEN "json0"
#endif
  if (!known) {
    // One string, in flash on AVR (the Mega's RAM budget has a few bytes to spare).
    char msg[kMsgSize];
    formatText(msg, TEXT("this device doesn't speak '%s' (it speaks: " ROBOSIM_SPOKEN ")"),
               se.encoding);
    sendNack(m.s, kConfig, msg);
    return;
  }
  sendAck(m.s);
  useEncoding(to);
}
#undef ROBOSIM_SPOKEN

// ---- Encoding -----------------------------------------------------------------------

void RoboSimDevice::useEncoding(protocol::Encoding encoding) {
  if (encoding == decoder_.encoding()) return;
  decoder_.setEncoding(encoding);  // starts empty: from the next byte on
  encoder_.setEncoding(encoding);
}

void RoboSimDevice::backToV0(bool newline) {
  if (decoder_.encoding() == protocol::Encoding::Json0) return;
  useEncoding(protocol::Encoding::Json0);
  if (newline) {
    const uint8_t lf = '\n';
    transport_->write(&lf, 1);
  }
}

void RoboSimDevice::checkNewClient() {
  const uint8_t clients = static_cast<uint8_t>(transport_->clients());
  if (clients == clients_) return;
  clients_ = clients;
  backToV0(false);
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
  raiseDeviceFault(Fault::Watchdog, -1, true, msg);  // in the encoding in use
  backToV0(true);  // the host is gone: the next session starts in v0 (ADR-0020)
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
      const IChannel& c = *channels_[row].channel;
      for (uint8_t col = 0; col < cols; ++col) {
        const double v = c.telemetry(signalOf(telemetry_fields_[col]));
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
      IChannel& c = *channels_[i].channel;
      if (enabled_only && !c.state().enabled) continue;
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
    case Result::NoMotor: {
      char code[16];  // the codes too: in flash on AVR
      sendNack(re, text(code, TEXT("NO_MOTOR")),
               formatText(msg, TEXT("channel %u has no motor (encoder only)"), c));
      return;
    }
    case Result::NotSupported: {
      char code[16];
      sendNack(re, text(code, TEXT("NOT_SUPPORTED")),
               formatText(msg, TEXT("channel %u can't do that"), c));
      return;
    }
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
