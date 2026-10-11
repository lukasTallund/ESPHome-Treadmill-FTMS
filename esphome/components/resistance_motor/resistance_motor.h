#pragma once
#include "homing.h"
#include "esphome/core/component.h"
#include "esphome/core/defines.h"
#include "esphome/core/hal.h"
#include "esphome/components/stepper/stepper.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/text_sensor/text_sensor.h"
#include "esphome/components/bike_controller/bike_controller.h"
#ifdef USE_TMC2209
#include "esphome/components/tmc2209/tmc2209.h"
#endif
#include <atomic>

namespace esphome::resistance_motor {
// Drives the resistance cable: homes against the slack-cable stop (StallGuard
// DIAG and/or a switch), then follows the controller's target position.
class ResistanceMotor : public Component {
 public:
  explicit ResistanceMotor(const HomingSettings &settings) : homing_(settings) {}
  void setup() override;
  void loop() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::DATA - 1; }

  void set_stepper(stepper::Stepper *stepper) { stepper_ = stepper; }
  void set_controller(bike_controller::BikeController *controller) { controller_ = controller; }
#ifdef USE_TMC2209
  void set_driver(tmc2209::TMC2209 *driver) { driver_ = driver; }
#endif
  void set_enable_pin(GPIOPin *pin) { enable_pin_ = pin; }
  void set_stall_pin(InternalGPIOPin *pin) { stall_pin_ = pin; }
  void set_home_pin(GPIOPin *pin) { home_pin_ = pin; }
  void set_speeds(float speed, float quiet_speed, float homing_speed) {
    speed_ = speed; quiet_speed_ = quiet_speed; homing_speed_ = homing_speed;
  }
  void set_accelerations(float acceleration, float quiet_acceleration) {
    acceleration_ = acceleration; quiet_acceleration_ = quiet_acceleration;
  }
  void set_homing_current(float amps) { homing_current_ = amps; }
  void set_home_on_boot(bool home) { home_on_boot_ = home; }
  void set_position_sensor(sensor::Sensor *sensor) { position_sensor_ = sensor; }
  void set_state_sensor(text_sensor::TextSensor *sensor) { state_sensor_ = sensor; }

  void home();
  // Calibration (after homing): follow a manual position instead of the
  // controller, to find and save the full-resistance travel.
  void set_calibration(bool calibration) { calibration_ = calibration; }
  void jog_to_mm(float mm) { jog_steps_ = static_cast<int32_t>(std::lround(mm * steps_per_mm_)); }
  void set_travel_mm(float mm) { homing_.set_travel(static_cast<int32_t>(std::lround(mm * steps_per_mm_))); }
  float position_mm() const { return homing_.homed() ? stepper_->current_position / steps_per_mm_ : NAN; }
  void set_steps_per_mm(float steps) { steps_per_mm_ = steps; }
  // Quiet: StealthChop only and reduced speed/acceleration.
  void set_quiet(bool quiet);
  bool homed() const { return homing_.homed(); }

 protected:
  static void stall_isr_(ResistanceMotor *motor) { motor->stalled_ = true; }
  void lost_position_(const char *reason);
  void apply_motion_(bool homing);
  void publish_();

  Homing homing_;
  stepper::Stepper *stepper_{nullptr};
  bike_controller::BikeController *controller_{nullptr};
#ifdef USE_TMC2209
  tmc2209::TMC2209 *driver_{nullptr};
#endif
  GPIOPin *enable_pin_{nullptr}, *home_pin_{nullptr};
  InternalGPIOPin *stall_pin_{nullptr};
  std::atomic<bool> stalled_{false};
  float speed_{2000}, quiet_speed_{800}, homing_speed_{400}, acceleration_{4000}, quiet_acceleration_{1500};
  float homing_current_{-1};
  bool home_on_boot_{false}, quiet_{true}, enabled_{false}, homing_motion_{false}, homing_current_on_{false};
  bool controller_homed_{false}, calibration_{false};
  int32_t jog_steps_{0};
  float steps_per_mm_{400};
  State published_state_{State::FAULT};
  bool state_published_{false};
  float published_position_{NAN};
  sensor::Sensor *position_sensor_{nullptr};
  text_sensor::TextSensor *state_sensor_{nullptr};
};
}  // namespace esphome::resistance_motor
