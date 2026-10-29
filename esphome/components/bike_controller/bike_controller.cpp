#include "bike_controller.h"
#include "esphome/core/hal.h"
#include "esphome/core/log.h"
#include <cstdarg>
#include <cstdio>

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
  if (gear_sensor_ != nullptr && controller_.step() != published_gear_) gear_sensor_->publish_state(controller_.step());
  published_gear_ = controller_.step();
}
void BikeController::event_(const char *format, ...) {
  char text[96];
  va_list args;
  va_start(args, format);
  vsnprintf(text, sizeof(text), format, args);
  va_end(args);
  ESP_LOGI(TAG, "%s", text);
  if (event_sensor_ != nullptr) event_sensor_->publish_state(text);
}
void BikeController::shift(int direction) {
  controller_.shift(direction);
  update();
  event_("Button %+d: %s %d", direction, MODES[static_cast<int>(controller_.mode())], controller_.step());
}
void BikeController::set_gear_ratio(float ratio) {
  controller_.set_gear_ratio(ratio);
  update();
  event_("Zwift gear ratio %.2f: gear %d", ratio, controller_.gear());
}
void BikeController::target_power(float watts) {
  bool entering = controller_.mode() != Mode::ERG;
  controller_.target_power(watts);
  update();
  if (entering) event_("Zwift ERG on, %.0f W", watts);
}
void BikeController::target_resistance(float level) { ESP_LOGD(TAG, "Ignored Zwift resistance target %.1f", level); }
void BikeController::simulation(float grade) {
  bool erg = controller_.mode() == Mode::ERG;
  controller_.simulation(grade);
  update();
  if (erg) event_("Zwift ERG off: %s %d", MODES[static_cast<int>(controller_.mode())], controller_.step());
}
void BikeController::control_stop() {
  bool erg = controller_.mode() == Mode::ERG;
  controller_.control_stop();
  update();
  if (erg) event_("Zwift stopped: %s %d", MODES[static_cast<int>(controller_.mode())], controller_.step());
}
void BikeController::set_base_mode(const std::string &mode) {
  controller_.set_base_mode(mode == "Simulation" ? Mode::SIMULATION : Mode::MANUAL);
  update();
  event_("Base mode %s: %s %d", mode.c_str(), MODES[static_cast<int>(controller_.mode())], controller_.step());
}
void BikeController::set_test_grade(float grade) {
  controller_.set_grade(grade);
  update();
}
void BikeController::dump_config() {
  ESP_LOGCONFIG(TAG, "Bike resistance controller (motor disabled until homed)");
  LOG_UPDATE_INTERVAL(this);
}
}  // namespace esphome::bike_controller
