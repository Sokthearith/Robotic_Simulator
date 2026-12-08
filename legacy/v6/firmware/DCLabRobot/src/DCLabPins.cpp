#include "DCLabPins.h"

#include "driver/gpio.h"
#include "sdkconfig.h"

namespace dclab {

const char* chipName() {
#if CONFIG_IDF_TARGET_ESP32S3
  return "esp32s3";
#elif CONFIG_IDF_TARGET_ESP32S2
  return "esp32s2";
#elif CONFIG_IDF_TARGET_ESP32C3
  return "esp32c3";
#elif CONFIG_IDF_TARGET_ESP32C6
  return "esp32c6";
#else
  return "esp32";
#endif
}

const char* pinProblem(int pin, PinUse use) {
  if (pin < 0) {
    return "is not set";
  }
  if (!GPIO_IS_VALID_GPIO(pin)) {
    return "does not exist on this chip";
  }
  if (use == PinUse::Output && !GPIO_IS_VALID_OUTPUT_GPIO(pin)) {
    return "is input-only";
  }

#if CONFIG_IDF_TARGET_ESP32
  if (pin >= 6 && pin <= 11) {
    return "is used by the flash chip";
  }
  if (pin == 1 || pin == 3) {
    return "is used by USB serial (TX0/RX0)";
  }
#elif CONFIG_IDF_TARGET_ESP32S3
  if (pin >= 26 && pin <= 32) {
    return "is used by the flash chip";
  }
#if ARDUINO_USB_CDC_ON_BOOT
  if (pin == 19 || pin == 20) {
    return "is used by native USB (Serial)";
  }
#else
  if (pin == 43 || pin == 44) {
    return "is used by USB serial (TX0/RX0)";
  }
#endif
#elif CONFIG_IDF_TARGET_ESP32C3
  if (pin >= 12 && pin <= 17) {
    return "is used by the flash chip";
  }
#if ARDUINO_USB_CDC_ON_BOOT
  if (pin == 18 || pin == 19) {
    return "is used by native USB (Serial)";
  }
#else
  if (pin == 20 || pin == 21) {
    return "is used by USB serial (TX0/RX0)";
  }
#endif
#endif
  return nullptr;
}

}  // namespace dclab
