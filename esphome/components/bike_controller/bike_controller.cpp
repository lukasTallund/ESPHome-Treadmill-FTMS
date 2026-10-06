#include "bike_controller.h"
#include "esphome/core/hal.h"
#include "esphome/core/log.h"

namespace esphome::bike_controller {
static const char *const TAG = "bike_controller";
static const char *const MODES[] = {"Manual", "Simulation", "ERG"};

void BikeController::setup() {
  if (power_ != nullptr)
    power_->add_on_state_callback([this](float watts) {
      controller_.measurement(watts, cadence_ != nullptr ? cadence_->state : NAN, millis());
    });
}
void BikeController::update() {
  float position = controller_.update(millis());
  bool changed = std::isnan(position) != std::isnan(published_position_) ||
                 (!std::isnan(position) && std::fabs(position - published_position_) >= 0.05f);
  if (position_sensor_ != nullptr && changed) position_sensor_->publish_state(position);
  if (changed) published_position_ = position;
  auto mode = static_cast<int>(controller_.mode());
  if (mode_sensor_ != nullptr && mode != published_mode_) {
    mode_sensor_->publish_state(MODES[mode]);
    ESP_LOGI(TAG, "Mode: %s", MODES[mode]);
  }
  published_mode_ = mode;
  if (gear_sensor_ != nullptr && controller_.gear() != published_gear_) gear_sensor_->publish_state(controller_.gear());
  published_gear_ = controller_.gear();
}
void BikeController::dump_config() {
  ESP_LOGCONFIG(TAG, "Bike resistance controller (motor disabled until homed)");
  LOG_UPDATE_INTERVAL(this);
}
}  // namespace esphome::bike_controller
