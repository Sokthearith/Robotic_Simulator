#include "Platform.h"

// Empty on the boards the simple API doesn't run on (Platform.h).
#if ROBOSIM_EASY_PLATFORM

#include "Parts.h"

#include <string.h>

#include "../channel/Channel.h"
#include "../protocol/json_scan.h"

namespace robosim {
namespace easy {
namespace detail {

namespace {

namespace json = protocol::json;

const char* const kStepperClosedLoopName[] = {"stepper_closed_loop"};
const char* const kStepperOpenLoopName[] = {"stepper_open_loop"};
const char* const kDcName[] = {"dc"};
const char* const kRcServoName[] = {"rc_servo"};
const char* const kNoMotorName[] = {"none"};
const char* const kQuadratureName[] = {"quadrature"};
const char* const kStepCountName[] = {"step_count"};
const char* const kAs5047Name[] = {"as5047_spi"};
const char* const kAs5600Name[] = {"as5600"};
const char* const kCommandedName[] = {"commanded"};

const char* const kControl[] = {"position", "velocity"};
const protocol::TelemetryField kTelemetry[] = {
    protocol::TelemetryField::Pos,
    protocol::TelemetryField::Vel,
    protocol::TelemetryField::Err,
    protocol::TelemetryField::Out,
#if ROBOSIM_DUAL_ENCODER
    protocol::TelemetryField::Pos2,  // listed only with a joint encoder (the last one)
#endif
};
constexpr uint8_t kTelemetryBase = 4;
const protocol::TelemetryField kEncoderOnlyTelemetry[] = {
    protocol::TelemetryField::Pos,
    protocol::TelemetryField::Vel,
#if ROBOSIM_DUAL_ENCODER
    protocol::TelemetryField::Pos2,
#endif
};
constexpr uint8_t kEncoderOnlyTelemetryBase = 2;

// Encoder-only and absolute-encoder kinds (the three public ones are below).
const PartsKind kStepperAs5047 = {kStepperClosedLoopName, kAs5047Name, true, true,
                                  PartsFamily::Pid};
const PartsKind kStepperAs5600 = {kStepperClosedLoopName, kAs5600Name, true, false,
                                  PartsFamily::Pid};
const PartsKind kDcAs5047 = {kDcName, kAs5047Name, false, true, PartsFamily::Pid};
const PartsKind kDcAs5600 = {kDcName, kAs5600Name, false, false, PartsFamily::Pid};
const PartsKind kOnlyQuadrature = {kNoMotorName, kQuadratureName, false, true,
                                   PartsFamily::EncoderOnly};
const PartsKind kOnlyAs5047 = {kNoMotorName, kAs5047Name, false, true, PartsFamily::EncoderOnly};
const PartsKind kOnlyAs5600 = {kNoMotorName, kAs5600Name, false, false, PartsFamily::EncoderOnly};

/// Calls `member(key, value)` for each member of `object`. An empty text is
/// an empty object. false: not an object, or `member` refused one.
template <typename F>
bool forEachMember(const char* object, F member) {
  const size_t end = strlen(object);
  const size_t start = json::skipSpace(object, 0, end);
  if (start >= end) {
    return true;
  }
  if (object[start] != '{') {
    return false;
  }
  json::MemberReader members(object, start, end);
  while (members.next()) {
    if (!member(members.key(), members.value())) {
      return false;
    }
  }
  return true;
}

/// "type": null, or the one string this driver is.
bool typeIs(const char* object, size_t value, const char* type) {
  const json::Kind kind = json::kindAt(object, value);
  return kind == json::Kind::Null ||
         (kind == json::Kind::String && json::stringIs(object, value, type));
}

/// A finite number (int or float).
bool numberIn(const char* object, size_t value, double lo, double hi, float* out) {
  const json::Kind kind = json::kindAt(object, value);
  if (kind != json::Kind::Int && kind != json::Kind::Float) {
    return false;
  }
  const double v = json::toDouble(object, value);
  if (!(v >= lo && v <= hi)) {  // NaN fails too
    return false;
  }
  *out = static_cast<float>(v);
  return true;
}

/// An integer in [lo, hi].
bool intIn(const char* object, size_t value, int64_t lo, int64_t hi, uint32_t* out) {
  int64_t v = 0;
  if (json::kindAt(object, value) != json::Kind::Int || !json::toInt64(object, value, &v) ||
      v < lo || v > hi) {
    return false;
  }
  *out = static_cast<uint32_t>(v);
  return true;
}

}  // namespace

const PartsKind kStepperClosedLoop = {kStepperClosedLoopName, kQuadratureName, true, true,
                                     PartsFamily::Pid};
const PartsKind kStepperOpenLoop = {kStepperOpenLoopName, kStepCountName, true, false,
                                    PartsFamily::Pid};
const PartsKind kDcQuadrature = {kDcName, kQuadratureName, false, true, PartsFamily::Pid};
const PartsKind kServo = {kRcServoName, kCommandedName, false, false, PartsFamily::Servo};

const PartsKind& closedLoopStepperKind(EncoderSpec::Kind encoder) {
  switch (encoder) {
    case EncoderSpec::Kind::As5047:
      return kStepperAs5047;
    case EncoderSpec::Kind::As5600:
      return kStepperAs5600;
    case EncoderSpec::Kind::Quadrature:
      break;
  }
  return kStepperClosedLoop;
}

const PartsKind& dcKind(EncoderSpec::Kind encoder) {
  switch (encoder) {
    case EncoderSpec::Kind::As5047:
      return kDcAs5047;
    case EncoderSpec::Kind::As5600:
      return kDcAs5600;
    case EncoderSpec::Kind::Quadrature:
      break;
  }
  return kDcQuadrature;
}

const PartsKind& encoderOnlyKind(EncoderSpec::Kind encoder) {
  switch (encoder) {
    case EncoderSpec::Kind::As5047:
      return kOnlyAs5047;
    case EncoderSpec::Kind::As5600:
      return kOnlyAs5600;
    case EncoderSpec::Kind::Quadrature:
      break;
  }
  return kOnlyQuadrature;
}

const char* const* encoderTypeName(EncoderSpec::Kind encoder) {
  switch (encoder) {
    case EncoderSpec::Kind::As5047:
      return kAs5047Name;
    case EncoderSpec::Kind::As5600:
      return kAs5600Name;
    case EncoderSpec::Kind::Quadrature:
      break;
  }
  return kQuadratureName;
}

ServoSettings servoSettings(const Servo& d) {
  constexpr float kRadPerDeg = kTwoPi / 360.0f;
  ServoSettings s;
  s.min_us = static_cast<uint16_t>(d.min_us > 0 && d.min_us < 65536 ? d.min_us : 0);
  s.max_us = static_cast<uint16_t>(d.max_us > 0 && d.max_us < 65536 ? d.max_us : 0);
  s.range = d.range_deg * kRadPerDeg;
  s.park = d.park_deg_ * kRadPerDeg;
  return s;
}

bool applyServo(ServoMotorBase& motor, const SettingsRequest& r) {
  ServoSettings s = motor.settings();
  if (r.has_min_us) s.min_us = static_cast<uint16_t>(r.min_us);
  if (r.has_max_us) s.max_us = static_cast<uint16_t>(r.max_us);
  if (r.has_range) s.range = r.range;
  if (r.has_park) s.park = r.park;
  return motor.setSettings(s);
}

bool parseSettings(const PartsKind& kind, const char* motor, const char* encoder,
                   SettingsRequest* out) {
  SettingsRequest r;
  const bool motor_ok = forEachMember(motor, [&](size_t key, size_t value) {
    if (json::stringIs(motor, key, "type")) {
      return typeIs(motor, value, kind.motor_type[0]);
    }
    if (kind.stepper && json::stringIs(motor, key, "steps_per_rev")) {
      r.has_steps_per_rev = true;
      return intIn(motor, value, 1, kMaxStepsPerRev, &r.steps_per_rev);
    }
    if (kind.stepper && json::stringIs(motor, key, "microsteps")) {
      r.has_microsteps = true;
      return intIn(motor, value, 1, kMaxMicrosteps, &r.microsteps) &&
             (r.microsteps & (r.microsteps - 1)) == 0;  // a power of two
    }
    if (kind.family == PartsFamily::Servo) {
      if (json::stringIs(motor, key, "min_us")) {
        r.has_min_us = true;
        return intIn(motor, value, ServoMotorBase::kMinPulseUs, ServoMotorBase::kMaxPulseUs,
                     &r.min_us);
      }
      if (json::stringIs(motor, key, "max_us")) {
        r.has_max_us = true;
        return intIn(motor, value, ServoMotorBase::kMinPulseUs, ServoMotorBase::kMaxPulseUs,
                     &r.max_us);
      }
      if (json::stringIs(motor, key, "range")) {
        r.has_range = true;
        return numberIn(motor, value, 0.0, ServoMotorBase::kMaxRange, &r.range) && r.range > 0.0f;
      }
      if (json::stringIs(motor, key, "park")) {
        r.has_park = true;
        return numberIn(motor, value, -ServoMotorBase::kMaxRange, ServoMotorBase::kMaxRange,
                        &r.park);
      }
    }
    return false;  // unknown key: a typo must not be ignored
  });
  const bool encoder_ok = forEachMember(encoder, [&](size_t key, size_t value) {
    if (json::stringIs(encoder, key, "type")) {
      return typeIs(encoder, value, kind.encoder_type[0]);
    }
    if (kind.cpr && json::stringIs(encoder, key, "cpr")) {
      r.has_cpr = true;
      return intIn(encoder, value, 1, kMaxCpr, &r.cpr);
    }
    return false;  // unknown key
  });
  if (!motor_ok || !encoder_ok) {
    return false;
  }
  *out = r;
  return true;
}

namespace {

/// true when the first `n` pins hold the same pin twice (-1 = unused, ignored).
bool repeats(const int* pins, size_t n) {
  for (size_t i = 0; i < n; ++i) {
    for (size_t j = i + 1; j < n; ++j) {
      if (pins[i] >= 0 && pins[i] == pins[j]) {
        return true;
      }
    }
  }
  return false;
}

/// The pins an encoder uses (-1: none), for the "used twice" check.
void encoderPins(const EncoderSpec* e, int* a, int* b) {
  *a = -1;
  *b = -1;
  if (e == nullptr) {
    return;
  }
  if (e->kind == EncoderSpec::Kind::Quadrature) {
    *a = e->quadrature.a_pin;
    *b = e->quadrature.b_pin;
  } else if (e->kind == EncoderSpec::Kind::As5047) {
    *a = e->cs_pin;
  }
}

}  // namespace

const char* checkEncoder(const EncoderSpec& e) {
  switch (e.kind) {
    case EncoderSpec::Kind::Quadrature:
      if (e.quadrature.a_pin < 0 || e.quadrature.b_pin < 0) {
        return "Quadrature: pins A and B are needed";
      }
      if (e.quadrature.cpr == 0 || e.quadrature.cpr > kMaxCpr) {
        return "Quadrature: counts per turn must be 1 to 16777216";
      }
      if (e.quadrature.a_pin == e.quadrature.b_pin) {
        return "the same pin is used twice";
      }
      return nullptr;
    case EncoderSpec::Kind::As5047:
      return e.cs_pin < 0 ? "As5047: its CS pin is needed" : nullptr;
    case EncoderSpec::Kind::As5600:
      return nullptr;
  }
  return "unknown encoder";
}

const char* checkServo(const Servo& d) {
  if (d.pin < 0) {
    return "Servo: its signal pin is needed";
  }
  const ServoSettings s = servoSettings(d);
  if (s.min_us < ServoMotorBase::kMinPulseUs || s.max_us > ServoMotorBase::kMaxPulseUs ||
      s.min_us >= s.max_us) {
    return "Servo: pulses must be 400 to 2600 us, min below max";
  }
  if (!(s.range > 0.0f && s.range <= ServoMotorBase::kMaxRange)) {
    return "Servo: the travel must be above 0 and at most 720 degrees";
  }
  if (!ServoMotorBase::valid(s)) {
    return "Servo: park() must be within the travel (+-range/2)";
  }
  return nullptr;
}

const char* checkStepDir(const StepDir& d, const EncoderSpec* encoder) {
  if (d.step_pin < 0 || d.dir_pin < 0) {
    return "StepDir: STEP and DIR pins are needed";
  }
  if (d.steps_per_rev_ == 0 || d.steps_per_rev_ > kMaxStepsPerRev) {
    return "StepDir: stepsPerRev must be 1 to 100000";
  }
  if (d.microsteps_ == 0 || d.microsteps_ > kMaxMicrosteps ||
      (d.microsteps_ & (d.microsteps_ - 1)) != 0) {
    return "StepDir: microsteps must be 1, 2, 4 ... 256";
  }
  if (d.max_step_rate_ == 0) {
    return "StepDir: maxStepRate must be above 0";
  }
  if (encoder != nullptr) {
    const char* e = checkEncoder(*encoder);
    if (e != nullptr) {
      return e;
    }
  }
  int a = -1;
  int b = -1;
  encoderPins(encoder, &a, &b);
  const int pins[] = {d.step_pin, d.dir_pin, d.enable_pin, a, b};
  return repeats(pins, sizeof(pins) / sizeof(pins[0])) ? "the same pin is used twice" : nullptr;
}

const char* checkPwmHBridge(const PwmHBridge& d, const EncoderSpec& encoder) {
  if (d.in_in && (d.pwm_pin < 0 || d.dir_pin < 0)) {
    return "PwmHBridge::inIn: pins IN1 and IN2 are needed";
  }
  if (d.pwm_pin < 0 || d.dir_pin < 0) {
    return "PwmHBridge: PWM and DIR (IN1) pins are needed";
  }
  if (d.in_in && d.in2_pin >= 0) {
    return "PwmHBridge::inIn already has IN2: no .in2()";
  }
  if (!(d.deadband_ >= 0.0f && d.deadband_ <= 0.5f)) {
    return "PwmHBridge: deadband must be 0 to 0.5";
  }
  if (d.frequency_hz_ != 0 && (d.frequency_hz_ < 100 || d.frequency_hz_ > 40000)) {
    return "PwmHBridge: frequency must be 100 to 40000 Hz";
  }
  const char* e = checkEncoder(encoder);
  if (e != nullptr) {
    return e;
  }
  int a = -1;
  int b = -1;
  encoderPins(&encoder, &a, &b);
  const int pins[] = {d.pwm_pin, d.dir_pin, d.in2_pin, d.enable_pin, a, b};
  return repeats(pins, sizeof(pins) / sizeof(pins[0])) ? "the same pin is used twice" : nullptr;
}

bool JointParts::configure(const char* motor, const char* encoder) {
  const PartsKind* k = kind();
  if (k == nullptr) {
    return false;
  }
  SettingsRequest r;
  if (!parseSettings(*k, motor, encoder, &r) || channel().state().enabled) {
    return false;
  }
  return apply(r);
}

ChannelInfo JointParts::pidInfo(const PartsKind& k) {
  const bool dual = joint_encoder_type_ != nullptr;
  ChannelInfo info;
  info.motor = {k.motor_type, 1};
  info.encoder = {k.encoder_type, 1};
  if (k.family == PartsFamily::EncoderOnly) {
    info.control = {kControl, 0};
    info.telemetry = kEncoderOnlyTelemetry;
    info.telemetry_count = kEncoderOnlyTelemetryBase + (dual ? 1 : 0);
  } else {
    info.control = {kControl, 2};
    info.telemetry = kTelemetry;
    info.telemetry_count = kTelemetryBase + (dual ? 1 : 0);
  }
  info.max_rate_hz = 1000;
  info.settings = this;
  if (k.family == PartsFamily::Pid) {
    info.gains = {Channel::kGainNames, Channel::kGainCount};
  }
#if ROBOSIM_DUAL_ENCODER
  if (dual) {
    info.encoder2 = {joint_encoder_type_, 1};
  }
#endif
  return info;
}

void JointParts::attachJointEncoder(IEncoder* encoder) {
#if ROBOSIM_DUAL_ENCODER
  Channel* ch = encoderChannel();
  if (ch != nullptr) {
    ch->setJointEncoder(encoder);
  }
#else
  (void)encoder;
#endif
}

void JointParts::addJointEncoderInfo(ChannelInfo& info) const {
#if ROBOSIM_DUAL_ENCODER
  if (joint_encoder_type_ != nullptr) {
    info.encoder2 = {joint_encoder_type_, 1};
  }
#else
  (void)info;
#endif
}

bool JointParts::addJointEncoder(const EncoderSpec& e, const char** error) {
#if ROBOSIM_DUAL_ENCODER
  if (!takesJointEncoder()) {
    *error = "jointEncoder(): this kind of joint can't have one (yet)";
    return false;
  }
  if (joint_encoder_type_ != nullptr) {
    *error = "jointEncoder(): the joint has one already";
    return false;
  }
  *error = checkEncoder(e);
  if (*error != nullptr) {
    return false;
  }
  IEncoder* enc = buildJointEncoder(joint_encoder_, e);
  if (enc == nullptr) {
    *error = "jointEncoder(): the encoder couldn't be built";
    return false;
  }
  attachJointEncoder(enc);
  joint_encoder_type_ = encoderTypeName(e.kind);
  return true;
#else
  (void)e;
  *error = "jointEncoder(): this build has no ROBOSIM_DUAL_ENCODER";
  return false;
#endif
}

bool JointParts::pidFollows(PidFollows f, const char** error) {
#if ROBOSIM_DUAL_ENCODER
  const PartsKind* k = kind();
  Channel* ch = encoderChannel();
  if (k == nullptr || k->family != PartsFamily::Pid || ch == nullptr) {
    *error = "pidFollows(): only for a stepper or DC motor joint";
    return false;
  }
  if (f == JOINT_ENCODER && joint_encoder_type_ == nullptr) {
    *error = "pidFollows(JOINT_ENCODER) needs .jointEncoder(...) first";
    return false;
  }
  if (!ch->setPidSource(f == JOINT_ENCODER ? PidSource::Joint : PidSource::Motor)) {
    *error = "pidFollows(): refused by the channel";
    return false;
  }
  return true;
#else
  (void)f;
  *error = "pidFollows(): this build has no ROBOSIM_DUAL_ENCODER";
  return false;
#endif
}

}  // namespace detail
}  // namespace easy
}  // namespace robosim

#endif  // ROBOSIM_EASY_PLATFORM
