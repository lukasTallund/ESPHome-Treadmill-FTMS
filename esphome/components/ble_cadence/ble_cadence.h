#pragma once
#include "measurement.h"
#include "esphome/core/component.h"
#include "esphome/core/automation.h"
#include "esphome/components/sensor/sensor.h"

namespace esphome::ble_cadence {
class BleCadence : public Component {
 public:
  void setup() override;
  void loop() override;
  void set_source(sensor::Sensor *source) { source_ = source; }
  void set_timeout(uint32_t timeout) { timeout_ = timeout; }
  Trigger<float> *get_cadence_trigger() { return &cadence_trigger_; }
 private:
  void update_(float value);
  sensor::Sensor *source_{nullptr};
  Trigger<float> cadence_trigger_;
  uint32_t timeout_{5000}, updated_{0};
  bool valid_{false};
};
extern float cadence_spm;
}  // namespace esphome::ble_cadence
