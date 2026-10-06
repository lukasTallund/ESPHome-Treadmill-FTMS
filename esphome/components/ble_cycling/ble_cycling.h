#pragma once

#include "esphome/components/cycling_data/measurement.h"
#include "esphome/core/component.h"
#include "esphome/components/ble_client/ble_client.h"
#include "esphome/components/sensor/sensor.h"

namespace esphome::ble_cycling {
using cycling_data::Bytes;
using cycling_data::CyclingState;
class BleCycling : public Component, public ble_client::BLEClientNode {
 public:
  void loop() override;
  void dump_config() override;
  void gattc_event_handler(esp_gattc_cb_event_t event, esp_gatt_if_t gattc_if,
                          esp_ble_gattc_cb_param_t *param) override;
  void set_power_sensor(sensor::Sensor *sensor) { power_sensor_ = sensor; }
  void set_cadence_sensor(sensor::Sensor *sensor) { cadence_sensor_ = sensor; }
  Bytes power_measurement() const { return state_.power_measurement(millis()); }
  Bytes cadence_measurement() const { return state_.cadence_measurement(); }
  Bytes indoor_bike_measurement(uint8_t heart_rate) const { return state_.indoor_bike_measurement(millis(), heart_rate); }
 private:
  void publish_();
  CyclingState state_;
  sensor::Sensor *power_sensor_{nullptr}, *cadence_sensor_{nullptr};
  uint16_t handle_{0};
  uint32_t published_{0};
  uint32_t logged_{0};
};
}  // namespace esphome::ble_cycling
