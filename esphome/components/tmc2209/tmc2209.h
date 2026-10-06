#pragma once
#include "protocol.h"
#include "esphome/core/component.h"
#include "esphome/components/uart/uart.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/text_sensor/text_sensor.h"
#include <functional>
#include <vector>

namespace esphome::tmc2209 {
// TMC2209 configuration and diagnostics over UART. Motion stays on STEP/DIR
// (e.g. the a4988 stepper platform).
class TMC2209 : public PollingComponent, public uart::UARTDevice {
 public:
  void setup() override;
  void update() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::DATA; }
  void set_address(uint8_t address) { address_ = address; }
  void set_r_sense(float ohms) { r_sense_ = ohms; }
  void set_run_current(float amps) { run_current_ = amps; }
  void set_hold_ratio(float ratio) { hold_ratio_ = ratio; }
  void set_microsteps(uint16_t microsteps) { microsteps_ = microsteps; }
  void set_reverse(bool reverse) { reverse_ = reverse; }
  void set_stall_threshold(uint8_t threshold) { stall_threshold_ = threshold; }
  void set_stall_min_speed(float steps_per_second) { stall_min_speed_ = steps_per_second; }
  void set_spreadcycle_speed(float steps_per_second) { spreadcycle_speed_ = steps_per_second; }
  void set_coolstep(bool enabled) { coolstep_ = enabled; }
  void set_stall_result_sensor(sensor::Sensor *sensor) { stall_result_sensor_ = sensor; }
  void set_status_sensor(text_sensor::TextSensor *sensor) { status_sensor_ = sensor; }

  // Temporarily changes the motor current (e.g. reduced while homing); a
  // negative value restores the configured run current.
  bool set_current(float amps);
  // Quiet: StealthChop at all speeds. Off: SpreadCycle above
  // spreadcycle_speed. StallGuard homing needs quiet (StealthChop).
  bool set_quiet(bool quiet);
  bool quiet() const { return quiet_; }
  // Over temperature, short circuit or no UART: do not drive the motor.
  bool fault() const { return fault_; }
  bool configured() const { return configured_; }
  // Called after the driver lost its configuration (power cycle of VM) and
  // was configured again: the motor position can no longer be trusted.
  void add_on_reset_callback(std::function<void()> callback) { reset_callbacks_.push_back(std::move(callback)); }

 protected:
  bool configure_();
  bool write_register_(uint8_t reg, uint32_t value);
  bool read_register_(uint8_t reg, uint32_t &value);
  void publish_status_(const char *status);

  uint8_t address_{0}, stall_threshold_{0};
  uint16_t microsteps_{16};
  float r_sense_{0.11f}, run_current_{0.6f}, hold_ratio_{0.5f}, stall_min_speed_{0}, current_{-1};
  float spreadcycle_speed_{0};
  bool reverse_{false}, configured_{false}, quiet_{true}, coolstep_{false}, fault_{true};
  uint32_t last_attempt_{0};
  std::string status_;
  sensor::Sensor *stall_result_sensor_{nullptr};
  text_sensor::TextSensor *status_sensor_{nullptr};
  std::vector<std::function<void()>> reset_callbacks_;
};
}  // namespace esphome::tmc2209
