// Pin checks for the ESP32 family.
#pragma once

#include <Arduino.h>

namespace dclab {

enum class PinUse : uint8_t {
  Input,
  Output,
};

// Returns nullptr when the pin can be used, otherwise a short reason.
const char* pinProblem(int pin, PinUse use);

// "esp32", "esp32s3", "esp32c3", ...
const char* chipName();

}  // namespace dclab
