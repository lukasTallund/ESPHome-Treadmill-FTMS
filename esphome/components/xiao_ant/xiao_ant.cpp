#include "xiao_ant.h"
#include "esphome/core/log.h"
#include <cmath>

namespace esphome::xiao_ant {
static const char *const TAG = "xiao_ant";
XiaoAnt *global_bridge = nullptr;
float cadence_spm = NAN;
const char *heart_rate_source = "ANT+ HRM";
void XiaoAnt::enable_(Stream &stream, uint8_t role, uint16_t device) {
  stream.enabled = true;
  stream.device = device;
  config_.roles |= role;
  if (role == BRIDGE_ROLE_HR) config_.hr = device;
  if (role == BRIDGE_ROLE_CADENCE) config_.cadence = device;
  if (role == BRIDGE_ROLE_POWER) config_.power = device;
}
std::string XiaoAnt::config_line() const {
  char line[48];
  bridge_config_format(&config_, line, sizeof(line));
  return line;
}
void XiaoAnt::set_scan(bool scan) {
  if (scan) config_.roles |= BRIDGE_ROLE_SCAN;
  else config_.roles &= ~BRIDGE_ROLE_SCAN;
  send_config_();
}
void XiaoAnt::send_config_() {
  config_sent_ = millis();
  if (uart_ != nullptr) uart_->write_str(config_line().c_str());
}
void XiaoAnt::setup() {
  global_bridge = this;
  send_config_();
  heart_rate_trigger_.trigger(NAN);
  cadence_trigger_.trigger(NAN);
  power_trigger_.trigger(NAN, NAN);
}
bool XiaoAnt::update_(Stream &stream, const char *name, uint16_t device, uint16_t sequence) {
  if (!stream.enabled || (stream.device != 0 && device != stream.device)) return false;
  if (!stream.seen || device != stream.source) {
    // Logged so a wildcard ("any") configuration reveals the real device ID.
    ESP_LOGI(TAG, "%s from ANT device %u", name, device);
    stream.source = device;
    stream.seen = false;
  }
  uint16_t advance = sequence - stream.sequence;
  if (stream.seen && (advance == 0 || advance > 32767)) return false;
  stream.sequence = sequence;
  stream.updated = millis();
  stream.valid = true;
  stream.seen = true;
  return true;
}
void XiaoAnt::accept_line(const std::string &line) {
  if (line.rfind("[ANT BOOT", 0) == 0) {
    hr_.valid = cadence_.valid = power_.valid = hr_.seen = cadence_.seen = power_.seen = false;
    cadence_spm = NAN;
    heart_rate_trigger_.trigger(NAN);
    cadence_trigger_.trigger(NAN);
    power_trigger_.trigger(NAN, NAN);
    send_config_();
    return;
  }
  ant_sensor_frame_t frame;
  ant_power_frame_t power;
  ant_battery_frame_t battery;
  ant_scan_frame_t scan;
  if (bridge_battery_parse(line.c_str(), &battery)) {
    if (hr_.enabled && (hr_.device == 0 || battery.device == hr_.device)) battery_trigger_.trigger(battery.percent);
    return;
  }
  if (bridge_scan_parse(line.c_str(), &scan)) {
    ESP_LOGI(TAG, "ANT scan: device %u type %u transmission %u RSSI %d dBm page %s", scan.device, scan.type,
             scan.transmission, scan.rssi, scan.page);
    scan_trigger_.trigger(scan.device, scan.type, scan.rssi, scan.page);
    return;
  }
  if (bridge_sensor_parse(line.c_str(), "HR", &frame) && frame.value > 0 && frame.value <= 255 &&
      update_(hr_, "Heart rate", frame.device, frame.sequence))
    heart_rate_trigger_.trigger(frame.value);
  else if (bridge_sensor_parse(line.c_str(), "CAD", &frame) && update_(cadence_, "Running cadence", frame.device, frame.sequence)) {
    cadence_spm = frame.value / 10.0f;
    cadence_trigger_.trigger(cadence_spm);
  } else if (bridge_power_parse(line.c_str(), &power) && update_(power_, "Bicycle power", power.device, power.sequence)) {
    power_trigger_.trigger(power.power, power.cadence == BRIDGE_CADENCE_UNAVAILABLE ? NAN : power.cadence);
  }
}
void XiaoAnt::loop() {
  if (millis() - config_sent_ >= 5000) send_config_();
  if (hr_.valid && millis() - hr_.updated > timeout_) {
    hr_.valid = false;
    heart_rate_trigger_.trigger(NAN);
  }
  if (cadence_.valid && millis() - cadence_.updated > timeout_) {
    cadence_.valid = false;
    cadence_spm = NAN;
    cadence_trigger_.trigger(NAN);
  }
  if (power_.valid && millis() - power_.updated > timeout_) {
    power_.valid = false;
    power_trigger_.trigger(NAN, NAN);
  }
}
}  // namespace esphome::xiao_ant
