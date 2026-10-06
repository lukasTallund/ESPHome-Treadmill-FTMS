#include "ant_cycling.h"
#include "esphome/core/log.h"
#include <cmath>

namespace esphome::ant_cycling {
static const char *const TAG = "ant_cycling";
void AntCycling::dump_config() { ESP_LOGCONFIG(TAG, "ANT+ Bicycle Power receiver via XIAO bridge"); }
void AntCycling::publish_() {
  if (power_sensor_) power_sensor_->publish_state(state_.power(millis()));
  if (cadence_sensor_) cadence_sensor_->publish_state(state_.cadence(millis()));
}
void AntCycling::accept(float power, float cadence) {
  if (!std::isfinite(power)) {
    state_.disconnect();
    crank_.restart();
    publish_();
    return;
  }
  auto watts = static_cast<int16_t>(std::lround(std::fmin(std::fmax(power, -32768.0f), 32767.0f)));
  state_.accept(crank_.measurement(watts, cadence, millis()), millis());
}
void AntCycling::loop() {
  if (millis() - published_ < 1000) return;
  published_ = millis();
  publish_();
}
}  // namespace esphome::ant_cycling
