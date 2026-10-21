#pragma once
#include "controller.h"
#include "bc2.h"
#include "esphome/core/component.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/text_sensor/text_sensor.h"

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

  // Commands from buttons, Zwift and the motor package.
  void shift(int direction) { controller_.shift(direction); update(); }
  void set_manual(float level) { controller_.set_manual(level); update(); }
  void set_gear_ratio(float ratio) { controller_.set_gear_ratio(ratio); update(); }
  void set_homed(bool homed) { controller_.set_homed(homed); update(); }
  void target_power(float watts) { controller_.target_power(watts); update(); }
  void target_resistance(float level) { controller_.target_resistance(level); update(); }
  void simulation(float grade) { controller_.simulation(grade); update(); }
  void control_stop() { controller_.control_stop(); update(); }
  float position() const { return controller_.position(); }
  // Read-only state for displays.
  const Controller &controller() const { return controller_; }

 private:
  Controller controller_;
  sensor::Sensor *power_{nullptr}, *cadence_{nullptr}, *position_sensor_{nullptr}, *gear_sensor_{nullptr};
  text_sensor::TextSensor *mode_sensor_{nullptr};
  float published_position_{NAN};
  int published_gear_{-1000};
  int published_mode_{-1};
};
}  // namespace esphome::bike_controller
