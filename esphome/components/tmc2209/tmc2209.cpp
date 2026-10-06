#include "tmc2209.h"
#include "esphome/core/hal.h"
#include "esphome/core/log.h"

namespace esphome::tmc2209 {
static const char *const TAG = "tmc2209";

void TMC2209::setup() {
  last_attempt_ = millis();
  if (!configure_()) ESP_LOGW(TAG, "Driver not configured (no valid UART reply); retrying");
}
bool TMC2209::read_register_(uint8_t reg, uint32_t &value) {
  uint8_t discard;
  while (available()) read_byte(&discard);
  write_array(read_datagram(address_, reg));
  flush();
  // Single-wire wiring echoes the 4 request bytes before the 8-byte reply.
  uint8_t buffer[16];
  size_t length = 0;
  uint32_t start = millis();
  while (millis() - start < 20 && length < sizeof(buffer)) {
    if (available() && read_byte(&buffer[length])) {
      ++length;
      if (parse_reply(buffer, length, reg, value)) return true;
    } else {
      delay(1);
    }
  }
  return false;
}
bool TMC2209::write_register_(uint8_t reg, uint32_t value) {
  uint32_t before, after;
  if (!read_register_(IFCNT, before)) return false;
  write_array(write_datagram(address_, reg, value));
  flush();
  // IFCNT counts accepted writes, so a lost or corrupted write is detected.
  if (!read_register_(IFCNT, after) || static_cast<uint8_t>(after - before) != 1) {
    ESP_LOGW(TAG, "Write to register 0x%02X not acknowledged", reg);
    return false;
  }
  return true;
}
bool TMC2209::set_current(float amps) {
  current_ = amps;
  auto scale = current_scale(amps < 0 ? run_current_ : amps, r_sense_);
  auto hold = static_cast<uint8_t>(std::lround(scale.cs * hold_ratio_));
  return write_register_(CHOPCONF, chopconf(microsteps_, scale.vsense)) &&
         write_register_(IHOLD_IRUN, ihold_irun(hold, scale.cs));
}
bool TMC2209::configure_() {
  configured_ = write_register_(GCONF, gconf(reverse_)) &&
                write_register_(GSTAT, 7) &&  // clear reset/error flags
                write_register_(TPOWERDOWN, 20) &&
                write_register_(TPWMTHRS, tpwmthrs(quiet_, spreadcycle_speed_)) &&
                write_register_(TCOOLTHRS, tcoolthrs(stall_min_speed_)) &&
                write_register_(COOLCONF, coolconf(coolstep_)) &&
                write_register_(SGTHRS, stall_threshold_) &&
                set_current(current_);
  if (configured_) {
    auto scale = current_scale(current_ < 0 ? run_current_ : current_, r_sense_);
    ESP_LOGI(TAG, "Configured: %.2f A RMS (CS %u, vsense %d), 1/%u microsteps", current_amps(scale.cs, scale.vsense, r_sense_),
             scale.cs, scale.vsense, microsteps_);
    publish_status_("OK");
  } else {
    publish_status_("No UART reply");
  }
  fault_ = !configured_;
  return configured_;
}
bool TMC2209::set_quiet(bool quiet) {
  if (quiet == quiet_ && configured_) return true;
  quiet_ = quiet;
  if (!configured_) return false;
  ESP_LOGI(TAG, "%s", quiet ? "Quiet: StealthChop at all speeds" : "Hybrid: SpreadCycle at high speed");
  return write_register_(TPWMTHRS, tpwmthrs(quiet_, spreadcycle_speed_));
}
void TMC2209::update() {
  if (!configured_) {
    if (millis() - last_attempt_ >= 5000) {
      last_attempt_ = millis();
      configure_();
    }
    return;
  }
  uint32_t gstat, status, result;
  if (!read_register_(GSTAT, gstat) || !read_register_(DRV_STATUS, status)) {
    configured_ = false;
    fault_ = true;
    publish_status_("No UART reply");
    return;
  }
  if (gstat & 1) {
    ESP_LOGW(TAG, "Driver reset detected (motor supply lost?); reconfiguring");
    if (configure_())
      for (auto &callback : reset_callbacks_) callback();
    return;
  }
  auto flags = driver_status(status);
  fault_ = driver_fault(flags);
  publish_status_(flags.short_circuit ? "Short circuit" : flags.over_temperature ? "Over temperature"
                  : (gstat & 2) ? "Driver error" : flags.warning ? "Temperature warning"
                  : flags.open_load && !flags.standstill ? "Open load" : "OK");
  if (stall_result_sensor_ != nullptr && read_register_(SG_RESULT, result)) stall_result_sensor_->publish_state(result);
}
void TMC2209::publish_status_(const char *status) {
  if (status_ == status) return;
  status_ = status;
  if (std::string(status) != "OK") ESP_LOGW(TAG, "Driver status: %s", status);
  if (status_sensor_ != nullptr) status_sensor_->publish_state(status);
}
void TMC2209::dump_config() {
  ESP_LOGCONFIG(TAG, "TMC2209 at UART address %u: %.2f A RMS, hold %.0f %%, 1/%u microsteps, Rsense %.3f ohm",
                address_, run_current_, hold_ratio_ * 100, microsteps_, r_sense_);
  ESP_LOGCONFIG(TAG, "  StallGuard threshold %u above %.0f steps/s; SpreadCycle above %.0f steps/s unless quiet; CoolStep %s",
                stall_threshold_, stall_min_speed_, spreadcycle_speed_, coolstep_ ? "on" : "off");
  LOG_UPDATE_INTERVAL(this);
}
}  // namespace esphome::tmc2209
