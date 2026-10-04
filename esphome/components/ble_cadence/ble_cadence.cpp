#include "ble_cadence.h"
#include "esphome/core/log.h"

namespace esphome::ble_cadence {
float cadence_spm = NAN;
void BleCadence::setup() {
  source_->add_on_state_callback([this](float value) { update_(value); });
  update_(NAN);
}
void BleCadence::update_(float value) {
  bool was_valid = valid_;
  float previous = cadence_spm;
  valid_ = std::isfinite(value) && value >= 0 && value <= 255;
  cadence_spm = valid_ ? value : NAN;
  if (valid_ && (!was_valid || previous != cadence_spm))
    ESP_LOGI("ble_cadence", "Running cadence: %.0f steps/min", cadence_spm);
  else if (!valid_ && was_valid)
    ESP_LOGI("ble_cadence", "Running cadence unavailable");
  if (valid_) updated_ = millis();
  cadence_trigger_.trigger(cadence_spm);
}
void BleCadence::loop() {
  if (valid_ && millis() - updated_ > timeout_) update_(NAN);
}
}  // namespace esphome::ble_cadence
