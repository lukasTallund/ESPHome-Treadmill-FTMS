#pragma once

#include "esphome/components/cycling_data/crank.h"
#include "esphome/core/component.h"
#include "esphome/components/sensor/sensor.h"

namespace esphome::ant_cycling {
using cycling_data::Bytes;

// Cycling source fed with instantaneous ANT+ power and cadence. Exposes the
// same measurement accessors as ble_cycling so either can back a DirCon bike.
class AntCycling : public Component {
 public:
  void loop() override;
  void dump_config() override;
  // NaN power marks the source as lost (bridge reboot or ANT timeout).
  void accept(float power, float cadence);
  void set_power_sensor(sensor::Sensor *sensor) { power_sensor_ = sensor; }
  void set_cadence_sensor(sensor::Sensor *sensor) { cadence_sensor_ = sensor; }
  Bytes power_measurement() const { return state_.power_measurement(millis()); }
  Bytes cadence_measurement() const { return state_.cadence_measurement(); }
  Bytes indoor_bike_measurement(uint8_t heart_rate) const { return state_.indoor_bike_measurement(millis(), heart_rate); }
  float power() const { return state_.power(millis()); }
  float cadence() const { return state_.cadence(millis()); }

 private:
  void publish_();
  cycling_data::CrankSynthesizer crank_;
  cycling_data::CyclingState state_;
  sensor::Sensor *power_sensor_{nullptr}, *cadence_sensor_{nullptr};
  uint32_t published_{0};
};
}  // namespace esphome::ant_cycling
