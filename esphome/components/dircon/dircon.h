#pragma once

#include "protocol.h"
#include "kickr_run.h"
#include "cycling_profile.h"
#include "bike_control.h"
#include "esphome/core/component.h"
#include "esphome/core/automation.h"
#include "esphome/core/defines.h"
#ifdef USE_ESP32_BLE_SERVER
#include "esphome/components/esp32_ble_server/ble_characteristic.h"
#endif

namespace esphome::dircon {
class Dircon : public Component {
 public:
  void setup() override;
  void loop() override;
  void dump_config() override;
  void on_shutdown() override;
  void set_port(uint16_t port) { port_ = port; }
  void set_name(const std::string &name) { name_ = name; }
  void set_cycling_profile(bool cycling) { cycling_ = cycling; }
  // Cycling profile only: accept FTMS resistance, power and simulation targets.
  void set_controllable(bool controllable) { controllable_ = controllable; }
  Trigger<float> *get_target_power_trigger() { return &target_power_trigger_; }
  Trigger<float> *get_target_resistance_trigger() { return &target_resistance_trigger_; }
  Trigger<float, float, float, float> *get_simulation_trigger() { return &simulation_trigger_; }
  Trigger<> *get_control_stop_trigger() { return &control_stop_trigger_; }
  void set_cycling_measurements(const treadmill::dircon::Bytes &power, const treadmill::dircon::Bytes &cadence,
                                const treadmill::dircon::Bytes &indoor_bike, uint8_t heart_rate) {
    cycling_power_ = power;
    cycling_cadence_ = cadence;
    cycling_indoor_bike_ = indoor_bike;
    cycling_hr_ = {0, heart_rate};
  }
#ifdef USE_ESP32_BLE_SERVER
  void set_grade_characteristic(esp32_ble_server::BLECharacteristic *characteristic) { grade_characteristic_ = characteristic; }
  void add_characteristic(const std::string &service, const std::string &id, uint8_t properties,
                          esp32_ble_server::BLECharacteristic *characteristic);
#endif
  Trigger<> *get_poll_trigger() { return &poll_trigger_; }
  bool has_clients() const;
  float get_setup_priority() const override { return setup_priority::AFTER_WIFI; }
 private:
  struct Client {
    int fd{-1};
    treadmill::dircon::Decoder decoder;
    treadmill::dircon::Session session;
    treadmill::dircon::Bytes pending;
    uint32_t pending_since{0};
  };
#ifdef USE_ESP32_BLE_SERVER
  bool write_(esp32_ble_server::BLECharacteristic *characteristic, const treadmill::dircon::UUID &id,
              const treadmill::dircon::Bytes &data);
#endif
  void close_(size_t index);
  bool queue_(Client &client, const treadmill::dircon::Packet &packet);
  bool flush_(Client &client);
  void notify_(Client &client, const treadmill::dircon::UUID &id);
  bool listen_();
  bool advertise_();
  bool can_control_() const;
  treadmill::dircon::Protocol protocol_;
  treadmill::dircon::KickrRunProfile kickr_run_;
#ifdef USE_ESP32_BLE_SERVER
  esp32_ble_server::BLECharacteristic *grade_characteristic_{nullptr};
#endif
  std::array<Client, 4> clients_;
  Trigger<> poll_trigger_;
  treadmill::dircon::BikeControlPoint bike_control_;
  Trigger<float> target_power_trigger_, target_resistance_trigger_;
  Trigger<float, float, float, float> simulation_trigger_;
  Trigger<> control_stop_trigger_;
  bool controllable_{false};
  int listener_{-1}, current_client_{-1}, owner_{-1};
  uint16_t port_{36866};
  std::string name_{"KICKR RUN"};
  std::string cycling_hostname_;
  bool cycling_host_registered_{false};
  bool cycling_{false};
  treadmill::dircon::Bytes cycling_power_{0, 0, 0, 0}, cycling_cadence_{2, 0, 0, 0, 0}, cycling_hr_{0, 0};
  treadmill::dircon::Bytes cycling_indoor_bike_{0x44, 0x02, 0, 0, 0, 0, 0, 0, 0};
  bool instance_named_{false};
  uint32_t last_name_attempt_{0};
  uint32_t last_cycling_announcement_{0};
  uint32_t last_poll_{0}, last_listen_attempt_{0};
};
}  // namespace esphome::dircon
