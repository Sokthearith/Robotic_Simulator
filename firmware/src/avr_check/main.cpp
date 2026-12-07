// avr_check: proves that RoboSimDevice compiles and fits on an 8-bit AVR
// (an Arduino Mega 2560: 8 KB of RAM, 256 KB of flash) before the real
// Arduino port (P4-T7, src/arduino_mega2560/) exists. COMPILE ONLY: it has no
// pins, no motor and no encoder, only the library's simulated channels, and
// nobody flashes it.
//
//   pio run -e avr_check -d firmware     (prints RAM and flash at the end)
//
// It uses the Mega's reduced settings from platformio.ini (config.h):
// a receive queue of 4 messages and 2 channels. The budget is 75 % of the
// RAM for everything static, leaving the rest for the stack.
#include <Arduino.h>
#include <RoboSimDevice.h>

using namespace robosim;

namespace {

/// ITransport over an Arduino Stream (here the USB serial port, Serial).
class StreamTransport : public ITransport {
 public:
  explicit StreamTransport(Stream& stream) : stream_(stream) {}
  int available() override { return stream_.available(); }
  int read() override { return stream_.read(); }
  size_t write(const uint8_t* data, size_t length) override {
    return stream_.write(data, length);
  }

 private:
  Stream& stream_;
};

/// The smallest IBoard: Arduino's 32-bit micros() extended to 64 bits (it
/// wraps every ~71 minutes). poll() and controlTick() both run in loop(), so
/// the lock stays a no-op.
class MinimalBoard : public IBoard {
 public:
  uint64_t micros() override {
    const uint32_t now = ::micros();
    if (now < last_) high_ += 1ull << 32;
    last_ = now;
    return high_ | now;
  }

 private:
  uint64_t high_ = 0;
  uint32_t last_ = 0;
};

SimMotor motor0;
SimEncoder encoder0(motor0);
PidChannel channel0(motor0, encoder0);
SimMotor motor1;
SimEncoder encoder1(motor1);
PidChannel channel1(motor1, encoder1);

MinimalBoard board;
StreamTransport transport(Serial);
RoboSimDevice device("avr-check", "arduino-mega2560", "0.0.0");

uint32_t last_tick_us = 0;

}  // namespace

void setup() {
  Serial.begin(115200);
  device.addChannel(channel0);
  device.addChannel(channel1);
  device.begin(transport, board);
  last_tick_us = ::micros();
}

void loop() {
  device.poll();
  // The control tick at 1 kHz, paced from loop(): simulated motors only.
  const uint32_t now = ::micros();
  if (now - last_tick_us >= 1000u) {
    last_tick_us += 1000u;
    motor0.step(0.001f);
    motor1.step(0.001f);
    device.controlTick(0.001f);
  }
}
