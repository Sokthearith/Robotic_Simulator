// Device protocol v0 messages (docs/DEVICE_PROTOCOL.md §3) as plain C++ structs.
// The same messages travel in either encoding: v0's JSON lines (json0) or
// binary protocol v1 (bin1, §8, protocol/bin1.h).
//
// Host -> device messages are what Json0Decoder produces: self-contained
// values (no pointers into the receive buffer), so a device can queue them.
// Device -> host messages are what Json0Encoder takes: they point at the
// caller's data and are only read while encoding.
//
// Units on the wire are actuator SI at the actuator output: rad (or m),
// rad/s, A, s. The firmware never knows robot geometry.
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace robosim {
namespace protocol {

constexpr int kProtocolVersion = 0;
constexpr size_t kMaxPayload = 512;  // bytes of JSON per line, without "*CRC" and the line end
constexpr size_t kMaxLine = kMaxPayload + 6;  // + "*XXXX\r": the longest line the framer keeps

// ---- Shared enums ------------------------------------------------------------

enum class StopMode : uint8_t { Decel, Hold, Disable };
enum class TelemetryField : uint8_t { Pos, Vel, Cur, Err, Out };
enum class DeviceState : uint8_t { Idle, Enabled, Fault, Estop };

const char* stopModeName(StopMode mode);
const char* telemetryFieldName(TelemetryField field);
const char* deviceStateName(DeviceState state);

// ---- Host -> device ----------------------------------------------------------

enum class HostType : uint8_t {
  Hello,
  GetCapabilities,
  GetStatus,
  ConfigureJoint,
  Enable,
  Disable,
  SetPosition,
  SetVelocity,
  GetFeedback,
  SetTelemetry,
  Heartbeat,
  Stop,
  ClearFault,
  SetZero,
  SetGains,
  SetEncoding,  // ADR-0020: switch the link to bin1 (or back to json0)
};
constexpr size_t kHostTypeCount = 16;

// The wire name, e.g. "SET_POSITION".
const char* hostTypeName(HostType type);

// `ch` when it is optional (ENABLE, DISABLE, GET_FEEDBACK, STOP, CLEAR_FAULT).
// Omitted (or null) means every channel.
struct OptionalChannel {
  bool present;
  uint8_t ch;
};

constexpr size_t kMaxHostName = 63;

struct HelloMessage {
  char host[kMaxHostName + 1];  // UTF-8, cut at kMaxHostName bytes, NUL-terminated
  uint16_t host_len;            // bytes in `host`
  uint16_t protocol_count;      // entries in "protocols" (at least 1)
  bool lists_protocol_0;        // false: answer NACK UNSUPPORTED_VERSION (§5)
};

struct JointLimits {
  double min;  // rad or m, min < max
  double max;
  double vel;  // > 0, rad/s or m/s
  double acc;  // > 0
};

struct PidGains {
  double kp;  // >= 0
  double ki;
  double kd;
  bool has_i_max;
  double i_max;  // >= 0
};

// Room for the "motor" and "encoder" objects of the shortest possible
// CONFIGURE_JOINT, with a NUL after each.
constexpr size_t kConfigureJointOverhead =
    sizeof(R"({"v":0,"s":0,"t":"CONFIGURE_JOINT","ch":0,"motor":,"encoder":,)"
           R"("limits":{"min":0,"max":1,"vel":1,"acc":1}})") -
    1;
constexpr size_t kMaxDriverSettings = kMaxPayload - kConfigureJointOverhead + 2;

struct ConfigureJointMessage {
  uint8_t ch;
  JointLimits limits;
  bool has_pid;
  PidGains pid;
  StopMode stop_mode;  // "decel" when omitted
  // The "motor" and "encoder" objects as the host sent them (valid JSON,
  // NUL-terminated), e.g. {"type":"as5047_spi","cpr":16384}.
  // Read them with settingNumber() / settingString() from protocol/decoder.h.
  uint16_t motor_offset;
  uint16_t motor_len;
  uint16_t encoder_offset;
  uint16_t encoder_len;
  char settings[kMaxDriverSettings];

  const char* motor() const { return settings + motor_offset; }
  const char* encoder() const { return settings + encoder_offset; }
};

struct SetPositionMessage {
  uint8_t ch;
  double pos;
  bool has_vel_max;
  double vel_max;  // > 0
  bool has_ack;
  bool ack;
  bool wantsAck() const { return !has_ack || ack; }  // "ack": false -> no ACK (§5)
};

struct SetVelocityMessage {
  uint8_t ch;
  double vel;
  bool has_ack;
  bool ack;
  bool wantsAck() const { return !has_ack || ack; }
};

// Upper bound on "fields" entries in one 512-byte line ("pos", is 6 bytes).
constexpr size_t kMaxTelemetryFieldsInMessage = 96;

struct SetTelemetryMessage {
  uint32_t rate_hz;  // 0 = off. Larger values than fit are saturated to 0xFFFFFFFF.
  uint8_t field_count;
  TelemetryField fields[kMaxTelemetryFieldsInMessage];
};

struct StopMessage {
  OptionalChannel ch;
  StopMode mode;  // "decel" when omitted
};

struct SetZeroMessage {
  uint8_t ch;
  double pos;
};

// SET_GAINS {ch, gains: {name: value, ...}} (ADR-0011). The decoder accepts
// what Python accepts: any names, at least one, values finite and >= 0. It
// keeps the first kMaxGains entries, each name cut at kMaxGainName bytes;
// `total` counts them all. A channel lists at most kMaxGains names of at most
// kMaxGainName bytes, and JSON keys are unique, so a cut name or an entry
// past kMaxGains can't be one of the channel's: the device answers INVALID.
constexpr size_t kMaxGains = 8;
constexpr size_t kMaxGainName = 23;

struct GainEntry {
  char name[kMaxGainName + 1];  // UTF-8, cut at kMaxGainName bytes, NUL-terminated
  uint8_t name_len;             // bytes in `name` (a NUL is a valid character of a name)
  bool cut;                     // the name was longer than kMaxGainName bytes
  double value;                 // finite, >= 0
};

struct SetGainsMessage {
  uint8_t ch;
  uint8_t total;  // entries in "gains" (at least 1)
  uint8_t count;  // entries kept in `gains`: min(total, kMaxGains)
  GainEntry gains[kMaxGains];
};

// SET_ENCODING {encoding} (ADR-0020). The decoder accepts what Python accepts:
// any non-empty string. It keeps kMaxEncodingName bytes; a longer name (`cut`)
// can't be one this device speaks, so the device answers NACK CONFIG.
constexpr size_t kMaxEncodingName = 15;

struct SetEncodingMessage {
  char encoding[kMaxEncodingName + 1];  // UTF-8, cut at kMaxEncodingName bytes, NUL-terminated
  uint8_t encoding_len;                 // bytes in `encoding`
  bool cut;                             // the name was longer than kMaxEncodingName bytes
};

struct HostMessage {
  HostType type;
  uint16_t s;
  union {
    HelloMessage hello;
    ConfigureJointMessage configure_joint;
    OptionalChannel enable;        // ENABLE
    OptionalChannel disable;       // DISABLE
    SetPositionMessage set_position;
    SetVelocityMessage set_velocity;
    OptionalChannel get_feedback;  // GET_FEEDBACK
    SetTelemetryMessage set_telemetry;
    StopMessage stop;
    OptionalChannel clear_fault;   // CLEAR_FAULT
    SetZeroMessage set_zero;
    SetGainsMessage set_gains;
    SetEncodingMessage set_encoding;
  };
  // GET_CAPABILITIES, GET_STATUS and HEARTBEAT have no fields.
};

// SET_GAINS must not make a queued message bigger (RAM on small boards).
static_assert(sizeof(SetGainsMessage) <= sizeof(ConfigureJointMessage),
              "SET_GAINS would grow every queued HostMessage");

// ---- Device -> host ----------------------------------------------------------

struct StringList {
  const char* const* items;
  uint8_t count;
};

struct HelloAck {
  uint16_t re;
  const char* device;
  const char* board;
  const char* fw;
  uint8_t protocol;  // 0
  const char* uid;
  uint16_t channels;
  StringList encodings;  // at least one, e.g. {"json0"}
};

struct ChannelCapabilities {
  uint8_t ch;
  StringList motor;    // e.g. {"stepper_closed_loop"}
  StringList encoder;  // e.g. {"quadrature", "as5047_spi"}
  StringList control;  // e.g. {"position", "velocity"}
  const TelemetryField* telemetry;
  uint8_t telemetry_count;
  uint32_t max_rate_hz;  // > 0
  StringList gains = {nullptr, 0};  // SET_GAINS names (ADR-0011); items nullptr: left out
};

struct Capabilities {
  uint16_t re;
  const ChannelCapabilities* channels;
  uint8_t channel_count;
  uint32_t watchdog_ms;       // > 0
  uint32_t max_telemetry_hz;  // > 0
  StringList features;
};

struct ChannelStatus {
  bool enabled;
  const char* fault;  // a fault code, or nullptr
  bool homed;
};

struct Status {
  uint16_t re;
  DeviceState state;
  const ChannelStatus* channels;
  uint8_t channel_count;
  uint64_t uptime_ms;
  bool has_vbus;
  double vbus;
};

struct Feedback {
  bool has_re;  // set when it answers GET_FEEDBACK
  uint16_t re;
  uint8_t ch;
  double pos;
  double vel;
  bool has_cur;
  double cur;
  uint64_t t_us;
};

struct Telemetry {
  uint64_t t_us;
  const double* values;  // rows * cols values, row by row: one row per channel
  uint8_t rows;
  uint8_t cols;  // in SET_TELEMETRY field order
};

struct Fault {
  bool has_ch;
  uint8_t ch;
  const char* code;  // e.g. "WATCHDOG" (DEVICE_PROTOCOL §6)
  const char* msg;   // nullptr is sent as ""
};

// ---- Sequence numbers --------------------------------------------------------

// One sender's sequence numbers: 0, 1, ..., 65535, 0, ... (§2).
class SequenceCounter {
 public:
  explicit SequenceCounter(uint16_t start = 0) : next_(start) {}
  uint16_t next() { return next_++; }
  uint16_t peek() const { return next_; }
  void reset(uint16_t start) { next_ = start; }

 private:
  uint16_t next_;
};

}  // namespace protocol
}  // namespace robosim
