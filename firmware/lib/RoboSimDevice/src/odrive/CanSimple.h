// CanSimple: the ODrive 0.5.x CAN protocol ("CANSimple"), the frames this
// library uses (ADR-0014). Encoding and decoding only: no bus, no state.
//
// - Arbitration id: `node_id << 5 | cmd`, 11 bits (node 0..63, cmd 0..31).
//   The MKS ODrive Mini runs ODrive firmware 0.5.x.
// - Payloads are little-endian; floats are IEEE-754 binary32.
// - Units are the ODrive's: turns and turns/s at the motor, Nm, A, V.
//   Converting to the joint (rad, gear ratio) is the channel's job (P5-T11).
// - Get_* requests are remote frames (RTR) with the reply's length; the ODrive
//   answers with a data frame of the same id.
//
// The frames, from the ODrive 0.5 CAN protocol documentation ("CAN Protocol",
// CANSimple message table) and as legacy/v6/firmware/DCLabRobot sends them:
//
// | cmd  | name                  | dir      | payload                                                 |
// |------|-----------------------|----------|---------------------------------------------------------|
// | 0x01 | Heartbeat             | ODrive → | u32 axis_error, u8 axis_state, u8 motor flags,           |
// |      |                       |          | u8 encoder flags, u8 controller flags (bit 7 traj_done)  |
// | 0x07 | Set_Axis_State        | → ODrive | u32 requested_state                                     |
// | 0x09 | Get_Encoder_Estimates | RTR / ←  | f32 pos (turns), f32 vel (turns/s)                      |
// | 0x0B | Set_Controller_Mode   | → ODrive | u32 control_mode, u32 input_mode                        |
// | 0x0C | Set_Input_Pos         | → ODrive | f32 input_pos, i16 vel_ff ×0.001, i16 torque_ff ×0.001  |
// | 0x0D | Set_Input_Vel         | → ODrive | f32 input_vel, f32 torque_ff                            |
// | 0x14 | Get_Iq                | RTR / ←  | f32 iq_setpoint, f32 iq_measured (A)                    |
// | 0x17 | Get_Vbus_Voltage      | RTR / ←  | f32 vbus (V)                                            |
// | 0x18 | Clear_Errors          | → ODrive | (none)                                                  |
// | 0x1A | Set_Pos_Gain          | → ODrive | f32 pos_gain ((turns/s)/turn)                           |
// | 0x1B | Set_Vel_Gains         | → ODrive | f32 vel_gain (Nm/(turns/s)), f32 vel_integrator_gain    |
//
// The heartbeat's bytes 5..7 are filled from firmware 0.5.4 on; older 0.5.x
// firmware may leave them 0. Nothing here depends on them but traj_done,
// which is informational.
//
// Pure C++, no Arduino headers: it builds on every target, AVR included.
#pragma once

#include <stdint.h>

#include "../can/ICanBus.h"

namespace robosim {
namespace cansimple {

/// The CANSimple command ids used here (the low 5 bits of the arbitration id).
enum class Cmd : uint8_t {
  Heartbeat = 0x01,
  SetAxisState = 0x07,
  GetEncoderEstimates = 0x09,
  SetControllerMode = 0x0B,
  SetInputPos = 0x0C,
  SetInputVel = 0x0D,
  SetLimits = 0x0F,  ///< vel_limit (turns/s) and current_lim (A), as f32 (P5-T11)
  GetIq = 0x14,
  GetVbusVoltage = 0x17,
  ClearErrors = 0x18,
  SetPosGain = 0x1A,
  SetVelGains = 0x1B,
};

/// ODrive 0.5.x AxisState values (the ones this library asks for or reads).
enum class AxisState : uint8_t {
  Undefined = 0,
  Idle = 1,
  StartupSequence = 2,
  FullCalibrationSequence = 3,
  MotorCalibration = 4,
  EncoderIndexSearch = 6,
  EncoderOffsetCalibration = 7,
  ClosedLoopControl = 8,
};

/// ODrive 0.5.x ControlMode.
enum class ControlMode : uint32_t {
  VoltageControl = 0,
  TorqueControl = 1,
  VelocityControl = 2,
  PositionControl = 3,
};

/// ODrive 0.5.x InputMode.
enum class InputMode : uint32_t {
  Inactive = 0,
  Passthrough = 1,
  VelRamp = 2,
  PosFilter = 3,
  MixChannels = 4,
  TrapTraj = 5,
  TorqueRamp = 6,
  Mirror = 7,
};

/// A few ODrive 0.5.x AxisError bits (axis.error), for tests and messages.
/// Any non-zero axis error puts the axis in IDLE.
namespace axis_error {
constexpr uint32_t kNone = 0;
constexpr uint32_t kInvalidState = 0x00000001;
constexpr uint32_t kDcBusUnderVoltage = 0x00000002;
constexpr uint32_t kDcBusOverVoltage = 0x00000004;
constexpr uint32_t kMotorFailed = 0x00000040;
constexpr uint32_t kEncoderFailed = 0x00000100;
constexpr uint32_t kControllerFailed = 0x00000200;
constexpr uint32_t kWatchdogTimerExpired = 0x00000800;
}  // namespace axis_error

/// The highest node id (6 bits).
constexpr uint8_t kMaxNodeId = 63;
/// How often an ODrive 0.5.x sends its heartbeat by default (axis.config.can.heartbeat_rate_ms).
constexpr uint32_t kDefaultHeartbeatMs = 100;

// ---- Ids ---------------------------------------------------------------------

/// The arbitration id `node << 5 | cmd` (node taken mod 64).
constexpr uint32_t frameId(uint8_t node, Cmd cmd) {
  return (static_cast<uint32_t>(node & 0x3F) << 5) | static_cast<uint32_t>(cmd);
}
/// The node of an id.
constexpr uint8_t nodeOf(uint32_t id) { return static_cast<uint8_t>((id >> 5) & 0x3F); }
/// The command of an id.
constexpr uint8_t cmdOf(uint32_t id) { return static_cast<uint8_t>(id & 0x1F); }
/// True when `frame` is a standard-id CANSimple frame for `node` with command `cmd`.
bool is(const CanFrame& frame, uint8_t node, Cmd cmd);

// ---- Little-endian helpers ---------------------------------------------------

void putU32(uint8_t* p, uint32_t v);
uint32_t getU32(const uint8_t* p);
void putI16(uint8_t* p, int16_t v);
int16_t getI16(const uint8_t* p);
void putF32(uint8_t* p, float v);
float getF32(const uint8_t* p);

// ---- Payloads ----------------------------------------------------------------

struct Heartbeat {
  uint32_t axis_error = 0;
  AxisState state = AxisState::Undefined;
  bool motor_error = false;       ///< byte 5 != 0 (0.5.4+)
  bool encoder_error = false;     ///< byte 6 != 0 (0.5.4+)
  bool controller_error = false;  ///< byte 7 bit 0 (0.5.4+)
  bool traj_done = false;         ///< byte 7 bit 7 (0.5.4+)
};

struct EncoderEstimates {
  float pos = 0.0f;  ///< turns
  float vel = 0.0f;  ///< turns/s
};

struct ControllerMode {
  ControlMode control = ControlMode::PositionControl;
  InputMode input = InputMode::Passthrough;
};

struct InputPos {
  float pos = 0.0f;        ///< turns
  float vel_ff = 0.0f;     ///< turns/s, sent as int16 × 0.001 (±32.767)
  float torque_ff = 0.0f;  ///< Nm, sent as int16 × 0.001 (±32.767)
};

struct InputVel {
  float vel = 0.0f;        ///< turns/s
  float torque_ff = 0.0f;  ///< Nm
};

struct Iq {
  float setpoint = 0.0f;  ///< A
  float measured = 0.0f;  ///< A
};

/// Set_Limits: controller.config.vel_limit and motor.config.current_lim.
struct DriveLimits {
  float vel_limit = 0.0f;      ///< turns/s
  float current_limit = 0.0f;  ///< A
};

struct VelGains {
  float vel_gain = 0.0f;             ///< Nm/(turns/s)
  float vel_integrator_gain = 0.0f;  ///< Nm/turn
};

// ---- Encoders: one frame each ------------------------------------------------

CanFrame heartbeat(uint8_t node, const Heartbeat& hb);
CanFrame setAxisState(uint8_t node, AxisState state);
CanFrame setControllerMode(uint8_t node, ControlMode control, InputMode input);
/// vel_ff and torque_ff are rounded to 0.001 and saturated to the int16 range.
CanFrame setInputPos(uint8_t node, const InputPos& in);
CanFrame setInputVel(uint8_t node, const InputVel& in);
CanFrame clearErrors(uint8_t node);
CanFrame setPosGain(uint8_t node, float pos_gain);
CanFrame setVelGains(uint8_t node, const VelGains& gains);
CanFrame setLimits(uint8_t node, const DriveLimits& limits);
/// The remote frame asking for a Get_* reply (len 8, as DCLabRobot sends it).
CanFrame request(uint8_t node, Cmd cmd);
CanFrame encoderEstimates(uint8_t node, const EncoderEstimates& est);
CanFrame iq(uint8_t node, const Iq& iq);
/// Bytes 4..7 are 0 (0.5.x sends only the voltage).
CanFrame vbusVoltage(uint8_t node, float vbus);

// ---- Decoders: false when the frame is too short or a remote frame -----------

bool decode(const CanFrame& f, Heartbeat* out);
bool decode(const CanFrame& f, EncoderEstimates* out);
bool decode(const CanFrame& f, ControllerMode* out);
bool decode(const CanFrame& f, InputPos* out);
bool decode(const CanFrame& f, InputVel* out);
bool decode(const CanFrame& f, Iq* out);
bool decode(const CanFrame& f, VelGains* out);
bool decode(const CanFrame& f, DriveLimits* out);
/// Set_Axis_State's requested state (any u32; the ODrive ignores unknown ones).
bool decodeAxisState(const CanFrame& f, uint32_t* out);
/// One f32 at byte 0: Set_Pos_Gain, Get_Vbus_Voltage.
bool decodeF32(const CanFrame& f, float* out);

// ---- The wire --------------------------------------------------------------

/// Bits a frame takes on the bus, interframe space included: 47 + 8·len for
/// a standard id (67 + 8·len extended; 0 data bits for a remote frame), plus
/// the worst-case stuff bits: (n − 1) / 4 for the n bits from SOF to the CRC
/// (n = 34 + 8·len, or 54 + 8·len extended). 135 bits for a standard frame
/// with 8 data bytes. The bus-load figure of P5-T11.
uint32_t frameBits(const CanFrame& frame);

}  // namespace cansimple
}  // namespace robosim
