// The native builds compile every library source: this file is empty there.
#if defined(ESP_PLATFORM)

#include "QuadratureEncoder.h"

#include <driver/gpio.h>
#include <esp_rom_sys.h>

#include <cmath>

#include "../../channel/Types.h"

namespace robosim {
namespace esp32 {

namespace {
/// Reaching a limit is what makes the driver accumulate; nothing to do here.
bool onLimit(pcnt_unit_handle_t, const pcnt_watch_event_data_t*, void*) { return false; }

void setPull(int pin, bool up) {
  const gpio_num_t gpio = static_cast<gpio_num_t>(pin);
  if (up) {
    gpio_pullup_en(gpio);
  } else {
    gpio_pullup_dis(gpio);
  }
}
}  // namespace

bool QuadratureEncoder::begin() {
  if (ready_) {
    return true;
  }
  if (config_.pin_a < 0 || config_.pin_b < 0 || config_.cpr == 0 || !(config_.max_rev_per_s > 0.0f)) {
    return false;
  }

  pcnt_unit_config_t unit_config = {};
  unit_config.low_limit = kLowLimit;
  unit_config.high_limit = kHighLimit;
  unit_config.flags.accum_count = 1;  // the driver extends the 16-bit counter
  if (pcnt_new_unit(&unit_config, &unit_) != ESP_OK) {
    unit_ = nullptr;
    return false;
  }

  if (config_.glitch_ns > 0) {
    pcnt_glitch_filter_config_t filter = {};
    filter.max_glitch_ns = config_.glitch_ns;
    if (pcnt_unit_set_glitch_filter(unit_, &filter) != ESP_OK) {
      return false;
    }
  }

  // x4 decoding: each channel counts both edges of one signal, the other
  // signal's level giving the direction.
  pcnt_chan_config_t a = {};
  a.edge_gpio_num = config_.pin_a;
  a.level_gpio_num = config_.pin_b;
  pcnt_chan_config_t b = {};
  b.edge_gpio_num = config_.pin_b;
  b.level_gpio_num = config_.pin_a;
  if (pcnt_new_channel(unit_, &a, &chan_a_) != ESP_OK ||
      pcnt_new_channel(unit_, &b, &chan_b_) != ESP_OK) {
    return false;
  }
  if (pcnt_channel_set_edge_action(chan_a_, PCNT_CHANNEL_EDGE_ACTION_DECREASE,
                                   PCNT_CHANNEL_EDGE_ACTION_INCREASE) != ESP_OK ||
      pcnt_channel_set_level_action(chan_a_, PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                    PCNT_CHANNEL_LEVEL_ACTION_INVERSE) != ESP_OK ||
      pcnt_channel_set_edge_action(chan_b_, PCNT_CHANNEL_EDGE_ACTION_INCREASE,
                                   PCNT_CHANNEL_EDGE_ACTION_DECREASE) != ESP_OK ||
      pcnt_channel_set_level_action(chan_b_, PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                    PCNT_CHANNEL_LEVEL_ACTION_INVERSE) != ESP_OK) {
    return false;
  }
  setPull(config_.pin_a, config_.pullups);
  setPull(config_.pin_b, config_.pullups);

  // Accumulating needs the limits as watch points, and their interrupt.
  pcnt_event_callbacks_t callbacks = {};
  callbacks.on_reach = &onLimit;
  if (pcnt_unit_add_watch_point(unit_, kHighLimit) != ESP_OK ||
      pcnt_unit_add_watch_point(unit_, kLowLimit) != ESP_OK ||
      pcnt_unit_register_event_callbacks(unit_, &callbacks, nullptr) != ESP_OK ||
      pcnt_unit_enable(unit_) != ESP_OK || pcnt_unit_clear_count(unit_) != ESP_OK ||
      pcnt_unit_start(unit_) != ESP_OK) {
    return false;
  }

  int raw = 0;
  if (!readRaw(&raw)) {
    return false;
  }
  last_raw_ = raw;
  counts_ = 0;
  velocity_ = 0.0f;
  jumped_ = false;
  ready_ = true;
  return true;
}

bool QuadratureEncoder::readRaw(int* out) const {
  return pcnt_unit_get_count(unit_, out) == ESP_OK;
}

bool QuadratureEncoder::setCpr(uint32_t cpr) {
  if (cpr == 0) {
    return false;
  }
  config_.cpr = cpr;
  return true;
}

void QuadratureEncoder::update(float dt) {
  if (!ready_ || !(dt > 0.0f)) {
    return;
  }
  int raw = 0;
  if (!readRaw(&raw)) {
    jumped_ = true;
    return;
  }
  // Two's-complement difference: right across the 32-bit count's wrap too.
  int32_t delta = static_cast<int32_t>(static_cast<uint32_t>(raw) - static_cast<uint32_t>(last_raw_));

  const float max_counts = config_.max_rev_per_s * static_cast<float>(config_.cpr) * dt + 4.0f;
  if (std::fabs(static_cast<float>(delta)) > max_counts) {
    // The 16-bit counter may have just reset at a limit, with the driver's
    // interrupt not yet run to add it: look again once it has.
    esp_rom_delay_us(5);
    if (readRaw(&raw)) {
      delta = static_cast<int32_t>(static_cast<uint32_t>(raw) - static_cast<uint32_t>(last_raw_));
    }
    if (std::fabs(static_cast<float>(delta)) > max_counts) {
      jumped_ = true;
    }
  }
  last_raw_ = raw;

  const int64_t d = config_.invert ? -static_cast<int64_t>(delta) : static_cast<int64_t>(delta);
  counts_ += d;

  const float rad_per_count = kTwoPi / static_cast<float>(config_.cpr);
  const float raw_velocity = static_cast<float>(d) * rad_per_count / dt;
  const float alpha = dt / (config_.velocity_tau_s + dt);
  velocity_ += alpha * (raw_velocity - velocity_);
}

float QuadratureEncoder::position() const {
  return static_cast<float>(static_cast<double>(counts_) * (2.0 * M_PI) /
                            static_cast<double>(config_.cpr));
}

}  // namespace esp32
}  // namespace robosim

#endif  // ESP_PLATFORM
