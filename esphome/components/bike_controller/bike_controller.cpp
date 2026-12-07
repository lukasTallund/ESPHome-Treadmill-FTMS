#include "bike_controller.h"
#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"
#include <cstdarg>
#include <cstdio>

namespace esphome::bike_controller {
static const char *const TAG = "bike_controller";
static const char *const MODES[] = {"Manual", "Simulation", "ERG"};

void BikeController::setup() {
  erg_model_pref_ = global_preferences->make_preference<ErgModel>(fnv1_hash("bike_erg_model_v5"));
  ErgModel model;
  // v4: 21 points, 0-100 % on the same grid; carried over once.
  struct ModelV4 { std::array<float, 21> level, confidence, samples; } old;
  auto old_pref = global_preferences->make_preference<ModelV4>(fnv1_hash("bike_erg_model_v4"));
  if (erg_model_pref_.load(&model)) {
    model_origin_ = controller_.set_erg_model(model) ? "restored" : "refused, starting model";
  } else if (old_pref.load(&old) &&
             controller_.set_erg_model_prefix(old.level.data(), old.confidence.data(), old.samples.data(), 21)) {
    model_origin_ = "carried over from v4";
    erg_model_pref_.save(&controller_.erg_model());
  } else {
    model_origin_ = "not found, starting model";
  }
  log_erg_model_(model_origin_);
  saved_model_version_ = logged_model_version_ = controller_.erg_model_version();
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
  // Every ERG model correction, so a ride's log shows what the brake did.
  if (controller_.erg_model_version() != logged_model_version_) {
    logged_model_version_ = controller_.erg_model_version();
    const auto &c = controller_.last_correction();
    event_("ERG learned at %.1f %%: %.0f W at %.0f rpm, model %.0f -> %.0f W", c.position, c.watts, c.cadence,
           c.before, c.after);
  }
  if (!origin_logged_ && millis() >= 60000) {
    origin_logged_ = true;
    log_erg_model_(model_origin_);
  }
  // Save what ERG learned at most once a minute.
  if (controller_.erg_model_version() != saved_model_version_ && millis() - saved_model_ms_ >= 60000)
    save_erg_model_();
}
void BikeController::save_erg_model_() {
  bool saved = erg_model_pref_.save(&controller_.erg_model());
  saved_model_version_ = controller_.erg_model_version();
  saved_model_ms_ = millis();
  log_erg_model_(saved ? "saved" : "SAVE FAILED");
}
void BikeController::log_erg_model_(const char *what) {
  // Every tenth of the travel at 80 rpm, in Home Assistant's history too, so
  // the model can be followed from ride to ride.
  const auto &model = controller_.erg_model();
  int sure = 0;
  for (float c : model.confidence) sure += c >= 0.5f;
  char points[96] = "";
  for (int i = 0, n = 0; i < ERG_POINTS && n < static_cast<int>(sizeof(points)); i += 2)
    n += snprintf(points + n, sizeof(points) - n, "%s%.0f", i ? "/" : "", std::exp(model.level[i]));
  event_("ERG model %s: %s W, %d/%d learned", what, points, sure, ERG_POINTS);
}
void BikeController::reset_erg_model() {
  controller_.reset_erg_model();
  logged_model_version_ = controller_.erg_model_version();
  save_erg_model_();
  event_("ERG model reset");
}
void BikeController::event_(const char *format, ...) {
  char text[160];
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
  else if (watts != logged_target_) ESP_LOGI(TAG, "ERG target %.0f W", watts);
  logged_target_ = watts;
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
void BikeController::set_range(float min_position, float max_position) {
  if (min_position == controller_.min_position() && max_position == controller_.max_position()) return;
  bool ok = controller_.set_range(min_position, max_position);
  update();
  event_("Range %.0f-%.0f %%%s: %s %d", min_position, max_position, ok ? "" : " refused",
         MODES[static_cast<int>(controller_.mode())], controller_.step());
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
