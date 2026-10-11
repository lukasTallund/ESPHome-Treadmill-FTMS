#include "resistance_motor.h"
#include "esphome/core/log.h"

namespace esphome::resistance_motor {
static const char *const TAG = "resistance_motor";
static const char *const STATES[] = {"Not homed", "Homing: release", "Homing: seek", "Homing: back off", "Homed", "Fault"};

void ResistanceMotor::setup() {
  if (enable_pin_ != nullptr) {
    enable_pin_->setup();
    enable_pin_->digital_write(false);  // Driver off until homing starts.
  }
  if (home_pin_ != nullptr) home_pin_->setup();
  if (stall_pin_ != nullptr) {
    stall_pin_->setup();
    stall_pin_->attach_interrupt(&ResistanceMotor::stall_isr_, this, gpio::INTERRUPT_RISING_EDGE);
  }
#ifdef USE_TMC2209
  if (driver_ != nullptr) driver_->add_on_reset_callback([this] { lost_position_("driver reset"); });
#endif
  stepper_->set_target(stepper_->current_position);
  apply_motion_(false);
  // The cable must not move unexpectedly at startup unless configured.
  if (home_on_boot_) home();
  publish_();
}
void ResistanceMotor::home() {
#ifdef USE_TMC2209
  if (driver_ != nullptr && driver_->fault()) {
    ESP_LOGW(TAG, "Not homing: driver fault or no UART reply");
    return;
  }
  // StallGuard only works in StealthChop.
  if (driver_ != nullptr) driver_->set_quiet(true);
#endif
  ESP_LOGI(TAG, "Homing towards the slack-cable stop");
  stalled_ = false;
  homing_.start(stepper_->current_position, millis());
}
void ResistanceMotor::set_quiet(bool quiet) {
  quiet_ = quiet;
  bool homing = homing_.state() == State::RELEASE || homing_.state() == State::SEEK || homing_.state() == State::BACKOFF;
#ifdef USE_TMC2209
  if (driver_ != nullptr && !homing) driver_->set_quiet(quiet);
#endif
  if (!homing) apply_motion_(false);
}
void ResistanceMotor::apply_motion_(bool homing) {
  homing_motion_ = homing;
  stepper_->set_max_speed(homing ? homing_speed_ : quiet_ ? quiet_speed_ : speed_);
  stepper_->set_acceleration(quiet_ ? quiet_acceleration_ : acceleration_);
  stepper_->set_deceleration(quiet_ ? quiet_acceleration_ : acceleration_);
  stepper_->on_update_speed();
}
void ResistanceMotor::lost_position_(const char *reason) {
  ESP_LOGW(TAG, "Position lost (%s); home again before automatic control", reason);
  bool homing = homing_.state() == State::RELEASE || homing_.state() == State::SEEK || homing_.state() == State::BACKOFF;
  if (homing) homing_.fault();
  else homing_.invalidate();
}
void ResistanceMotor::loop() {
  uint32_t now = millis();
#ifdef USE_TMC2209
  if (driver_ != nullptr && driver_->fault() && (homing_.homed() || homing_motion_)) {
    ESP_LOGE(TAG, "Driver fault: motor stopped");
    homing_.fault();
  }
#endif
  bool at_stop = home_pin_ != nullptr && home_pin_->digital_read();
  bool stalled = stalled_.exchange(false);
  // Hitting the stop switch while homed means steps were lost.
  if (homing_.homed() && at_stop && stepper_->current_position > 0) lost_position_("stop switch while running");
  auto command = homing_.update(stepper_->current_position, stepper_->has_reached_target(), stalled, at_stop, now);

  if (command.set_zero) {
    ESP_LOGI(TAG, "Stop found at step %d", static_cast<int>(stepper_->current_position));
    stepper_->report_position(0);
  }
  bool homing = command.enable && !homing_.homed();
  if (homing != homing_motion_) apply_motion_(homing);
#ifdef USE_TMC2209
  if (driver_ != nullptr && homing_current_ > 0 && command.homing_current != homing_current_on_) {
    driver_->set_current(command.homing_current ? homing_current_ : -1);
    homing_current_on_ = command.homing_current;
  }
  if (driver_ != nullptr && !homing && homing_.homed() && driver_->quiet() != quiet_) driver_->set_quiet(quiet_);
#endif
  if (command.has_target) {
    stepper_->set_target(command.target);
  } else if (homing_.homed() && calibration_) {
    stepper_->set_target(std::clamp(jog_steps_, static_cast<int32_t>(0), homing_.max_seek()));
  } else if (homing_.homed()) {
    float percent = controller_->position();
    if (std::isfinite(percent)) stepper_->set_target(homing_.target_for(percent));
  } else {
    stepper_->set_target(stepper_->current_position);  // Stop immediately.
  }
  if (command.enable != enabled_) {
    enabled_ = command.enable;
    if (enable_pin_ != nullptr) enable_pin_->digital_write(enabled_);
  }
  if (homing_.homed() != controller_homed_) {
    controller_homed_ = homing_.homed();
    controller_->set_homed(controller_homed_);
  }
  publish_();
}
void ResistanceMotor::publish_() {
  auto state = homing_.state();
  if (!state_published_ || state != published_state_) {
    if (state_sensor_ != nullptr) state_sensor_->publish_state(STATES[static_cast<int>(state)]);
    ESP_LOGI(TAG, "%s", STATES[static_cast<int>(state)]);
    published_state_ = state;
    state_published_ = true;
  }
  float position = homing_.homed() ? homing_.percent_at(stepper_->current_position) : NAN;
  bool changed = std::isnan(position) != std::isnan(published_position_) ||
                 (!std::isnan(position) && std::fabs(position - published_position_) >= 0.5f);
  if (changed) {
    published_position_ = position;
    if (position_sensor_ != nullptr) position_sensor_->publish_state(position);
  }
}
void ResistanceMotor::dump_config() {
  ESP_LOGCONFIG(TAG, "Resistance motor: homes on %s%s%s, %s",
                stall_pin_ != nullptr ? "StallGuard" : "", stall_pin_ != nullptr && home_pin_ != nullptr ? " or " : "",
                home_pin_ != nullptr ? "stop switch" : "", home_on_boot_ ? "at boot" : "on command");
  LOG_PIN("  Enable Pin: ", enable_pin_);
  LOG_PIN("  Stall (DIAG) Pin: ", stall_pin_);
  LOG_PIN("  Home Pin: ", home_pin_);
}
}  // namespace esphome::resistance_motor
