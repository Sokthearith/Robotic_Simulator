#include "protocol/messages.h"

#include "compat.h"

namespace robosim {
namespace protocol {

ROBOSIM_NO_SWITCH_TABLE const char* stopModeName(StopMode mode) {
  switch (mode) {
    case StopMode::Decel:
      return "decel";
    case StopMode::Hold:
      return "hold";
    case StopMode::Disable:
      return "disable";
  }
  return "?";
}

ROBOSIM_NO_SWITCH_TABLE const char* telemetryFieldName(TelemetryField field) {
  switch (field) {
    case TelemetryField::Pos:
      return "pos";
    case TelemetryField::Vel:
      return "vel";
    case TelemetryField::Cur:
      return "cur";
    case TelemetryField::Err:
      return "err";
    case TelemetryField::Out:
      return "out";
    case TelemetryField::Pos2:
#if ROBOSIM_DUAL_ENCODER
      return "pos2";
#else
      break;  // not in this build (its RAM budget): never decoded or sent
#endif
  }
  return "?";
}

ROBOSIM_NO_SWITCH_TABLE const char* deviceStateName(DeviceState state) {
  switch (state) {
    case DeviceState::Idle:
      return "idle";
    case DeviceState::Enabled:
      return "enabled";
    case DeviceState::Fault:
      return "fault";
    case DeviceState::Estop:
      return "estop";
  }
  return "?";
}

ROBOSIM_NO_SWITCH_TABLE const char* hostTypeName(HostType type) {
  switch (type) {
    case HostType::Hello:
      return "HELLO";
    case HostType::GetCapabilities:
      return "GET_CAPABILITIES";
    case HostType::GetStatus:
      return "GET_STATUS";
    case HostType::ConfigureJoint:
      return "CONFIGURE_JOINT";
    case HostType::Enable:
      return "ENABLE";
    case HostType::Disable:
      return "DISABLE";
    case HostType::SetPosition:
      return "SET_POSITION";
    case HostType::SetVelocity:
      return "SET_VELOCITY";
    case HostType::GetFeedback:
      return "GET_FEEDBACK";
    case HostType::SetTelemetry:
      return "SET_TELEMETRY";
    case HostType::Heartbeat:
      return "HEARTBEAT";
    case HostType::Stop:
      return "STOP";
    case HostType::ClearFault:
      return "CLEAR_FAULT";
    case HostType::SetZero:
      return "SET_ZERO";
    case HostType::SetGains:
      return "SET_GAINS";
    case HostType::SetEncoding:
      return "SET_ENCODING";
    case HostType::GetGains:
#if ROBOSIM_GET_GAINS
      return "GET_GAINS";
#else
      break;
#endif
    case HostType::TestMove:
#if ROBOSIM_TEST_MOVE
      return "TEST_MOVE";
#else
      break;
#endif
  }
  return nullptr;  // left out of this build
}

#if ROBOSIM_TEST_MOVE
ROBOSIM_NO_SWITCH_TABLE const char* testMoveEndName(TestMoveEnd end) {
  switch (end) {
    case TestMoveEnd::Travel:
      return "travel";
    case TestMoveEnd::Timeout:
      return "timeout";
    case TestMoveEnd::Stopped:
      break;
  }
  return "stopped";
}
#endif

}  // namespace protocol
}  // namespace robosim
