#include "device/ChannelInfo.h"

#include "channel/Channel.h"

namespace robosim {

namespace {
const char* const kMotors[] = {"stepper_closed_loop"};
const char* const kEncoders[] = {"quadrature", "as5047_spi"};
const char* const kControl[] = {"position", "velocity"};
const protocol::TelemetryField kTelemetry[] = {
    protocol::TelemetryField::Pos, protocol::TelemetryField::Vel, protocol::TelemetryField::Cur,
    protocol::TelemetryField::Err, protocol::TelemetryField::Out,
};
}  // namespace

ChannelInfo ChannelInfo::defaults() {
  ChannelInfo info;
  info.motor = {kMotors, 1};
  info.encoder = {kEncoders, 2};
  info.control = {kControl, 2};
  info.telemetry = kTelemetry;
  info.telemetry_count = 5;
  info.max_rate_hz = 1000;
  info.settings = nullptr;
  info.gains = {nullptr, 0};
  return info;
}

ChannelInfo ChannelInfo::pidDefaults() {
  ChannelInfo info = defaults();
  info.gains = {Channel::kGainNames, Channel::kGainCount};
  return info;
}

}  // namespace robosim
