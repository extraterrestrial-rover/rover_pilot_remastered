#pragma once

#include <driver/pulse_cnt.h>
#include "config.h"

namespace encoders {

// A conflicting input assignment can disable a motor output when PCNT routes the pin.
constexpr bool pins_available() {
  constexpr int reserved[] = {
      kFrontMotor.dir_pin, kFrontMotor.pwm_pin, kRearMotor.dir_pin, kRearMotor.pwm_pin,
#if HAS_MIDDLE_MOTOR
      kMiddleMotor.dir_pin, kMiddleMotor.pwm_pin,
#endif
      W5500_SCLK_PIN, W5500_MOSI_PIN, W5500_MISO_PIN, W5500_CS_PIN, W5500_INT_PIN, W5500_RST_PIN,
      STATUS_LED_PIN, 1, 3};  // UART0
  constexpr int inputs[] = {kFrontEncoder.a, kFrontEncoder.b, kRearEncoder.a, kRearEncoder.b};
  for (int i = 0; i < 4; ++i) {
    for (int pin : reserved) if (inputs[i] == pin) return false;
    for (int j = 0; j < i; ++j) if (inputs[i] == inputs[j]) return false;
  }
  return true;
}
static_assert(pins_available(), "Encoder GPIOs must be distinct and free on this board");

// Count both edges of A. B reverses the sign on alternate edges so a full cycle gives +/-2.
inline pcnt_unit_handle_t start(EncoderPins pins) {
  pcnt_unit_config_t config = {};
  config.low_limit = -30000;
  config.high_limit = 30000;
  config.flags.accum_count = true;
  pcnt_unit_handle_t unit = nullptr;
  ESP_ERROR_CHECK(pcnt_new_unit(&config, &unit));
  pcnt_chan_config_t inputs = {};
  inputs.edge_gpio_num = pins.a;
  inputs.level_gpio_num = pins.b;
  pcnt_channel_handle_t channel = nullptr;
  ESP_ERROR_CHECK(pcnt_new_channel(unit, &inputs, &channel));
  ESP_ERROR_CHECK(pcnt_channel_set_edge_action(channel, PCNT_CHANNEL_EDGE_ACTION_INCREASE,
                                               PCNT_CHANNEL_EDGE_ACTION_DECREASE));
  ESP_ERROR_CHECK(pcnt_channel_set_level_action(channel, PCNT_CHANNEL_LEVEL_ACTION_INVERSE,
                                                PCNT_CHANNEL_LEVEL_ACTION_KEEP));
  // The driver accumulates overflows only when both limits have watch points.
  ESP_ERROR_CHECK(pcnt_unit_add_watch_point(unit, config.low_limit));
  ESP_ERROR_CHECK(pcnt_unit_add_watch_point(unit, config.high_limit));
  ESP_ERROR_CHECK(pcnt_unit_enable(unit));
  ESP_ERROR_CHECK(pcnt_unit_clear_count(unit));
  ESP_ERROR_CHECK(pcnt_unit_start(unit));
  return unit;
}

}  // namespace encoders
