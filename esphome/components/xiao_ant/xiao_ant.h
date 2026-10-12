#pragma once
#include "frame.h"
#include "esphome/core/component.h"
#include "esphome/core/automation.h"
#include "esphome/components/uart/uart_component.h"

namespace esphome::xiao_ant {
class XiaoAnt : public Component {
 public:
  void setup() override;
  float get_setup_priority() const override { return setup_priority::AFTER_WIFI; }
  void loop() override;
  void accept_line(const std::string &line);
  // Roles start disabled. Receive device 0 accepts any device of the type;
  // footpod device 0 lets the XIAO derive its ID from the chip.
  void enable_heart_rate(uint16_t device) { enable_(hr_, BRIDGE_ROLE_HR, device); }
  void enable_cadence(uint16_t device) { enable_(cadence_, BRIDGE_ROLE_CADENCE, device); }
  void enable_power(uint16_t device) { enable_(power_, BRIDGE_ROLE_POWER, device); }
  void enable_footpod(uint16_t device) { config_.roles |= BRIDGE_ROLE_FOOTPOD; config_.footpod = device; }
  // Background scan for any ANT+ device; sent to the XIAO immediately.
  void set_scan(bool scan);
  void set_uart(uart::UARTComponent *uart) { uart_ = uart; }
  void set_timeout(uint32_t timeout) { timeout_ = timeout; }
  // The XIAO keeps no configuration of its own: this line is sent at setup,
  // after every XIAO boot and periodically in case a line was lost.
  std::string config_line() const;
  // ANT device number of the latest source (0 = none yet); shows the real ID
  // behind a wildcard configuration.
  uint16_t heart_rate_device() const { return hr_.source; }
  uint16_t cadence_device() const { return cadence_.source; }
  uint16_t power_device() const { return power_.source; }
  Trigger<float> *get_heart_rate_trigger() { return &heart_rate_trigger_; }
  Trigger<float> *get_cadence_trigger() { return &cadence_trigger_; }
  // Watts and crank RPM; both NaN when the power source expires.
  Trigger<float, float> *get_power_trigger() { return &power_trigger_; }
  // Strap battery in percent (ANT+ HRM page 7), when the strap reports it.
  Trigger<float> *get_battery_trigger() { return &battery_trigger_; }
  // Device number, device type, RSSI (dBm, 0 = unknown) and the raw page.
  Trigger<int, int, int, std::string> *get_scan_trigger() { return &scan_trigger_; }
 private:
  struct Stream { uint16_t device{0}, source{0}, sequence{0}; uint32_t updated{0}; bool enabled{false}, valid{false}, seen{false}; };
  void enable_(Stream &stream, uint8_t role, uint16_t device);
  bool update_(Stream &stream, const char *name, uint16_t device, uint16_t sequence);
  void send_config_();
  Stream hr_, cadence_, power_;
  bridge_config_t config_{};
  uart::UARTComponent *uart_{nullptr};
  Trigger<float> heart_rate_trigger_, cadence_trigger_;
  Trigger<float, float> power_trigger_;
  Trigger<float> battery_trigger_;
  Trigger<int, int, int, std::string> scan_trigger_;
  uint32_t timeout_{5000}, config_sent_{0};
};
extern XiaoAnt *global_bridge;
extern float cadence_spm;
// Name of the heart-rate source currently shown (set by the YAML merge).
extern const char *heart_rate_source;
}  // namespace esphome::xiao_ant
