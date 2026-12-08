#include "CanSimple.h"

#include <string.h>

#include "../compat.h"

namespace robosim {
namespace cansimple {

namespace {

CanFrame frame(uint8_t node, Cmd cmd, uint8_t len) {
  CanFrame f;
  f.id = frameId(node, cmd);
  f.len = len;
  return f;
}

int16_t toI16Milli(float x) {
  if (!isfinite(x)) {
    return 0;
  }
  const float scaled = x * 1000.0f;
  if (scaled >= 32767.0f) {
    return 32767;
  }
  if (scaled <= -32768.0f) {
    return -32768;
  }
  return static_cast<int16_t>(lround(scaled));
}

bool dataFrame(const CanFrame& f, uint8_t min_len) { return !f.rtr && f.len >= min_len; }

}  // namespace

bool is(const CanFrame& f, uint8_t node, Cmd cmd) {
  return !f.extended && f.id == frameId(node, cmd);
}

void putU32(uint8_t* p, uint32_t v) {
  p[0] = static_cast<uint8_t>(v);
  p[1] = static_cast<uint8_t>(v >> 8);
  p[2] = static_cast<uint8_t>(v >> 16);
  p[3] = static_cast<uint8_t>(v >> 24);
}

uint32_t getU32(const uint8_t* p) {
  return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
         (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
}

void putI16(uint8_t* p, int16_t v) {
  const uint16_t u = static_cast<uint16_t>(v);
  p[0] = static_cast<uint8_t>(u);
  p[1] = static_cast<uint8_t>(u >> 8);
}

int16_t getI16(const uint8_t* p) {
  return static_cast<int16_t>(static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8));
}

void putF32(uint8_t* p, float v) {
  static_assert(sizeof(float) == 4, "CANSimple floats are 32 bits");
  uint32_t bits;
  memcpy(&bits, &v, 4);
  putU32(p, bits);
}

float getF32(const uint8_t* p) {
  const uint32_t bits = getU32(p);
  float v;
  memcpy(&v, &bits, 4);
  return v;
}

// ---- Encoders ------------------------------------------------------------------

CanFrame heartbeat(uint8_t node, const Heartbeat& hb) {
  CanFrame f = frame(node, Cmd::Heartbeat, 8);
  putU32(f.data, hb.axis_error);
  f.data[4] = static_cast<uint8_t>(hb.state);
  f.data[5] = hb.motor_error ? 1 : 0;
  f.data[6] = hb.encoder_error ? 1 : 0;
  f.data[7] = static_cast<uint8_t>((hb.controller_error ? 0x01 : 0x00) | (hb.traj_done ? 0x80 : 0x00));
  return f;
}

CanFrame setAxisState(uint8_t node, AxisState state) {
  CanFrame f = frame(node, Cmd::SetAxisState, 4);
  putU32(f.data, static_cast<uint32_t>(state));
  return f;
}

CanFrame setControllerMode(uint8_t node, ControlMode control, InputMode input) {
  CanFrame f = frame(node, Cmd::SetControllerMode, 8);
  putU32(f.data, static_cast<uint32_t>(control));
  putU32(f.data + 4, static_cast<uint32_t>(input));
  return f;
}

CanFrame setInputPos(uint8_t node, const InputPos& in) {
  CanFrame f = frame(node, Cmd::SetInputPos, 8);
  putF32(f.data, in.pos);
  putI16(f.data + 4, toI16Milli(in.vel_ff));
  putI16(f.data + 6, toI16Milli(in.torque_ff));
  return f;
}

CanFrame setInputVel(uint8_t node, const InputVel& in) {
  CanFrame f = frame(node, Cmd::SetInputVel, 8);
  putF32(f.data, in.vel);
  putF32(f.data + 4, in.torque_ff);
  return f;
}

CanFrame clearErrors(uint8_t node) { return frame(node, Cmd::ClearErrors, 0); }

CanFrame setPosGain(uint8_t node, float pos_gain) {
  CanFrame f = frame(node, Cmd::SetPosGain, 4);
  putF32(f.data, pos_gain);
  return f;
}

CanFrame setVelGains(uint8_t node, const VelGains& gains) {
  CanFrame f = frame(node, Cmd::SetVelGains, 8);
  putF32(f.data, gains.vel_gain);
  putF32(f.data + 4, gains.vel_integrator_gain);
  return f;
}

CanFrame setLimits(uint8_t node, const DriveLimits& limits) {
  CanFrame f = frame(node, Cmd::SetLimits, 8);
  putF32(f.data, limits.vel_limit);
  putF32(f.data + 4, limits.current_limit);
  return f;
}

CanFrame request(uint8_t node, Cmd cmd) {
  CanFrame f = frame(node, cmd, 8);
  f.rtr = true;
  return f;
}

CanFrame encoderEstimates(uint8_t node, const EncoderEstimates& est) {
  CanFrame f = frame(node, Cmd::GetEncoderEstimates, 8);
  putF32(f.data, est.pos);
  putF32(f.data + 4, est.vel);
  return f;
}

CanFrame iq(uint8_t node, const Iq& value) {
  CanFrame f = frame(node, Cmd::GetIq, 8);
  putF32(f.data, value.setpoint);
  putF32(f.data + 4, value.measured);
  return f;
}

CanFrame vbusVoltage(uint8_t node, float vbus) {
  CanFrame f = frame(node, Cmd::GetVbusVoltage, 8);
  putF32(f.data, vbus);
  return f;
}

// ---- Decoders ------------------------------------------------------------------

bool decode(const CanFrame& f, Heartbeat* out) {
  if (!dataFrame(f, 5)) {
    return false;
  }
  out->axis_error = getU32(f.data);
  out->state = static_cast<AxisState>(f.data[4]);
  out->motor_error = f.len > 5 && f.data[5] != 0;
  out->encoder_error = f.len > 6 && f.data[6] != 0;
  out->controller_error = f.len > 7 && (f.data[7] & 0x01) != 0;
  out->traj_done = f.len > 7 && (f.data[7] & 0x80) != 0;
  return true;
}

bool decode(const CanFrame& f, EncoderEstimates* out) {
  if (!dataFrame(f, 8)) {
    return false;
  }
  out->pos = getF32(f.data);
  out->vel = getF32(f.data + 4);
  return true;
}

bool decode(const CanFrame& f, ControllerMode* out) {
  if (!dataFrame(f, 8)) {
    return false;
  }
  out->control = static_cast<ControlMode>(getU32(f.data));
  out->input = static_cast<InputMode>(getU32(f.data + 4));
  return true;
}

bool decode(const CanFrame& f, InputPos* out) {
  if (!dataFrame(f, 4)) {
    return false;
  }
  out->pos = getF32(f.data);
  out->vel_ff = f.len >= 6 ? getI16(f.data + 4) * 0.001f : 0.0f;
  out->torque_ff = f.len >= 8 ? getI16(f.data + 6) * 0.001f : 0.0f;
  return true;
}

bool decode(const CanFrame& f, InputVel* out) {
  if (!dataFrame(f, 4)) {
    return false;
  }
  out->vel = getF32(f.data);
  out->torque_ff = f.len >= 8 ? getF32(f.data + 4) : 0.0f;
  return true;
}

bool decode(const CanFrame& f, Iq* out) {
  if (!dataFrame(f, 8)) {
    return false;
  }
  out->setpoint = getF32(f.data);
  out->measured = getF32(f.data + 4);
  return true;
}

bool decode(const CanFrame& f, VelGains* out) {
  if (!dataFrame(f, 8)) {
    return false;
  }
  out->vel_gain = getF32(f.data);
  out->vel_integrator_gain = getF32(f.data + 4);
  return true;
}

bool decode(const CanFrame& f, DriveLimits* out) {
  if (!dataFrame(f, 8)) {
    return false;
  }
  out->vel_limit = getF32(f.data);
  out->current_limit = getF32(f.data + 4);
  return true;
}

bool decodeAxisState(const CanFrame& f, uint32_t* out) {
  if (!dataFrame(f, 4)) {
    return false;
  }
  *out = getU32(f.data);
  return true;
}

bool decodeF32(const CanFrame& f, float* out) {
  if (!dataFrame(f, 4)) {
    return false;
  }
  *out = getF32(f.data);
  return true;
}

uint32_t frameBits(const CanFrame& f) {
  const uint32_t data_bits = f.rtr ? 0u : 8u * (f.len > 8 ? 8u : f.len);
  const uint32_t stuffed = (f.extended ? 54u : 34u) + data_bits;
  return stuffed + 13u + (stuffed - 1u) / 4u;  // + CRC delimiter, ACK, EOF, IFS
}

}  // namespace cansimple
}  // namespace robosim
