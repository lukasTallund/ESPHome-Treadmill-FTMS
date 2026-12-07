#pragma once
#include "controller.h"
#include "bc2.h"
#include "esphome/core/component.h"
#include "esphome/core/preferences.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/text_sensor/text_sensor.h"
#include <string>

namespace esphome::bike_controller {
// ESPHome wrapper: feeds the controller from the cycling sensors and
// publishes the target actuator position for a motor package.
class BikeController : public PollingComponent {
 public:
  explicit BikeController(const Settings &settings) : controller_(settings) {}
  void setup() override;
  void update() override;
  void dump_config() override;
  void set_power_sensor(sensor::Sensor *sensor) { power_ = sensor; }
  void set_cadence_sensor(sensor::Sensor *sensor) { cadence_ = sensor; }
  void set_position_sensor(sensor::Sensor *sensor) { position_sensor_ = sensor; }
  void set_gear_sensor(sensor::Sensor *sensor) { gear_sensor_ = sensor; }
  void set_mode_sensor(text_sensor::TextSensor *sensor) { mode_sensor_ = sensor; }
  // What last changed the resistance (a button, Zwift, a mode change), for
  // finding unexpected jumps in Home Assistant's history.
  void set_event_sensor(text_sensor::TextSensor *sensor) { event_sensor_ = sensor; }

  // Commands from buttons and the actuator package.
  void shift(int direction);
  void set_gear_ratio(float ratio);
  void set_homed(bool homed) { controller_.set_homed(homed); update(); }

  // Zwift's commands. Resistance targets are ignored: Manual stays local and
  // only ERG takes over.
  void target_power(float watts);
  void target_resistance(float level);
  void simulation(float grade);
  void control_stop();

  // Base mode from Home Assistant: "Manual" or "Simulation". Simulation
  // follows Zwift's grade, or the test grade without Zwift.
  void set_base_mode(const std::string &mode);
  void set_test_grade(float grade);
  // The part of the travel in use, in % of the calibrated travel (see
  // Controller::set_range); above 100 % pulls past the calibrated end.
  void set_range(float min_position, float max_position);
  // Forgets what ERG learned about the brake (e.g. after recalibrating the
  // actuator), back to the configured starting model.
  void reset_erg_model();
  float position() const { return controller_.position(); }
  // Read-only state for displays.
  const Controller &controller() const { return controller_; }

 private:
  void event_(const char *format, ...);
  void save_erg_model_();
  void log_erg_model_(const char *what);
  Controller controller_;
  // The learned ERG model survives reboots; saved at most once a minute
  // while it learns.
  ESPPreferenceObject erg_model_pref_;
  uint32_t saved_model_version_{0}, saved_model_ms_{0}, logged_model_version_{0};
  // How setup() found the stored model, logged again once a log client can
  // have connected (the boot log itself is usually missed).
  const char *model_origin_{""};
  bool origin_logged_{false};
  float logged_target_{NAN};
  text_sensor::TextSensor *event_sensor_{nullptr};
  sensor::Sensor *power_{nullptr}, *cadence_{nullptr}, *position_sensor_{nullptr}, *gear_sensor_{nullptr};
  text_sensor::TextSensor *mode_sensor_{nullptr};
  float published_position_{NAN};
  int published_gear_{-1000};
  int published_mode_{-1};
};
}  // namespace esphome::bike_controller
