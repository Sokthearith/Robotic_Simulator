// The native builds compile every library source: this file is empty there.
#if defined(ESP_PLATFORM)

// The legacy driver still works in ESP-IDF 6; see TwaiCanBus.h.
#ifndef CONFIG_TWAI_SUPPRESS_DEPRECATE_WARN
#define CONFIG_TWAI_SUPPRESS_DEPRECATE_WARN 1
#endif

#include "TwaiCanBus.h"

#include <driver/twai.h>
#include <esp_timer.h>
#include <string.h>

namespace robosim {
namespace esp32 {

namespace {

bool timing(uint32_t bitrate, twai_timing_config_t* out) {
  switch (bitrate) {
    case 125000: {
      const twai_timing_config_t t = TWAI_TIMING_CONFIG_125KBITS();
      *out = t;
      return true;
    }
    case 250000: {
      const twai_timing_config_t t = TWAI_TIMING_CONFIG_250KBITS();
      *out = t;
      return true;
    }
    case 500000: {
      const twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS();
      *out = t;
      return true;
    }
    case 1000000: {
      const twai_timing_config_t t = TWAI_TIMING_CONFIG_1MBITS();
      *out = t;
      return true;
    }
    default:
      return false;
  }
}

uint32_t nowMs() { return static_cast<uint32_t>(esp_timer_get_time() / 1000); }

}  // namespace

bool TwaiCanBus::begin() {
  if (installed_) {
    if (running_) twai_stop();
    twai_driver_uninstall();
    installed_ = running_ = recovering_ = false;
  }
  healthy_ = false;

  twai_timing_config_t t;
  if (!timing(config_.bitrate, &t) || config_.tx_pin < 0 || config_.rx_pin < 0) {
    return false;
  }
  twai_general_config_t g =
      TWAI_GENERAL_CONFIG_DEFAULT(static_cast<gpio_num_t>(config_.tx_pin),
                                  static_cast<gpio_num_t>(config_.rx_pin), TWAI_MODE_NORMAL);
  g.tx_queue_len = 0;  // the ordered software queue (tx_) feeds the controller
  tx_.clear();
  g.rx_queue_len = config_.rx_queue;
  const twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  if (twai_driver_install(&g, &t, &f) != ESP_OK) {
    return false;
  }
  installed_ = true;
  if (twai_start() != ESP_OK) {
    return false;
  }
  running_ = true;
  healthy_ = true;
  last_status_ms_ = nowMs();
  return true;
}

bool TwaiCanBus::send(const CanFrame& frame) {
  if (!running_ || !healthy_ || frame.len > 8 || !tx_.push(frame)) {
    ++stats_.tx_dropped;
    return false;
  }
  ++stats_.sent;
  pump();
  return true;
}

bool TwaiCanBus::sendFirst(const CanFrame& frame) {
  if (!running_ || !healthy_ || frame.len > 8 || !tx_.pushFront(frame)) {
    ++stats_.tx_dropped;
    return false;
  }
  ++stats_.sent;
  pump();
  return true;
}

void TwaiCanBus::pump() {
  const CanFrame* next = tx_.front();
  if (next == nullptr || !running_) {
    return;
  }
  twai_message_t m;
  memset(&m, 0, sizeof(m));
  m.identifier = next->id;
  m.extd = next->extended ? 1 : 0;
  m.rtr = next->rtr ? 1 : 0;
  m.data_length_code = next->len;
  if (!next->rtr) {
    memcpy(m.data, next->data, next->len);
  }
  // Without a driver queue, ESP_FAIL means the controller is still busy
  // with the previous frame: try again at the next pump.
  const esp_err_t r = twai_transmit(&m, 0);
  if (r == ESP_OK) {
    in_controller_ = *next;
    tx_.pop();
  } else if (r != ESP_FAIL) {
    refresh(true);  // not running: a bus off? find out now
  }
}

uint8_t TwaiCanBus::dropPending(uint32_t mask, uint32_t match) {
  uint8_t dropped = tx_.removeMatching(mask, match);
  twai_status_info_t s;
  if (running_ && twai_get_status_info(&s) == ESP_OK && s.msgs_to_tx > 0 &&
      !in_controller_.extended && (in_controller_.id & mask) == match) {
    // Still waiting for the bus: abort it (reset mode aborts a transmission).
    twai_stop();
    running_ = twai_start() == ESP_OK;
    healthy_ = running_;
    ++dropped;
  }
  stats_.tx_dropped += dropped;
  return dropped;
}

bool TwaiCanBus::receive(CanFrame* frame) {
  if (!installed_) {
    return false;
  }
  refresh(false);
  pump();
  twai_message_t m;
  if (twai_receive(&m, 0) != ESP_OK) {
    return false;
  }
  frame->id = m.identifier;
  frame->extended = m.extd != 0;
  frame->rtr = m.rtr != 0;
  frame->len = m.data_length_code > 8 ? 8 : m.data_length_code;
  memset(frame->data, 0, sizeof(frame->data));
  if (!frame->rtr) {
    memcpy(frame->data, m.data, frame->len);
  }
  ++stats_.received;
  return true;
}

void TwaiCanBus::refresh(bool force) {
  const uint32_t now = nowMs();
  if (!force && now - last_status_ms_ < kStatusPeriodMs) {
    return;
  }
  last_status_ms_ = now;
  twai_status_info_t s;
  if (twai_get_status_info(&s) != ESP_OK) {
    healthy_ = false;
    return;
  }
  tx_errors_ = s.tx_error_counter;
  rx_errors_ = s.rx_error_counter;
  stats_.rx_overruns = s.rx_missed_count + s.rx_overrun_count;
  stats_.bus_errors = s.bus_error_count;
  switch (s.state) {
    case TWAI_STATE_RUNNING:
      healthy_ = true;
      break;
    case TWAI_STATE_BUS_OFF:
      healthy_ = false;
      tx_.clear();  // stale commands mustn't reach the drive when the bus comes back
      if (!recovering_ && twai_initiate_recovery() == ESP_OK) {
        recovering_ = true;
      }
      break;
    case TWAI_STATE_RECOVERING:
      healthy_ = false;
      break;
    case TWAI_STATE_STOPPED:
    default:
      // Recovery ends in STOPPED: start again.
      healthy_ = false;
      running_ = false;
      if (twai_start() == ESP_OK) {
        running_ = true;
        recovering_ = false;
        healthy_ = true;
      }
      break;
  }
}

}  // namespace esp32
}  // namespace robosim

#endif  // ESP_PLATFORM
