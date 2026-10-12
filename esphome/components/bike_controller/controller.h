#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace esphome::bike_controller {
// Resistance controller core without hardware dependencies. Output is a
// target actuator position in percent of the calibrated travel; the motor
// package maps it to steps. All defaults are starting points for
// commissioning, not calibrated values.
struct Settings {
  float min_position{0}, max_position{100};
  float manual_step{5};               // % per button press
  float sim_flat{30}, sim_gain{4};     // % at 0 % grade, % per grade %
  float gear_step{4};                  // % per gear in simulation
  int gears{10};                       // gear range: -gears..+gears
  // % per W and % per W·s. Simulated with 1 Hz power samples, these settle
  // a 200 W step in 4-10 s for bikes giving 3-12 W per % of travel; around
  // 20 W/% they oscillate. Retune once the brake's W/% is measured.
  float erg_kp{0.1f}, erg_ki{0.1f};
  float erg_rate{10};                  // max % per second while regulating
  float erg_min_cadence{30};           // RPM; below this ERG holds position
  float power_filter_s{1.0f};          // power low-pass time constant
  uint32_t stale_ms{3000};             // measurements older than this are ignored
};

enum class Mode : uint8_t { MANUAL, SIMULATION, ERG };

class Controller {
 public:
  explicit Controller(const Settings &settings = {}) : s_(settings), position_(settings.min_position),
                                                         manual_(settings.min_position) {}

  // The motor stays disabled (NaN output) until its position is known.
  void set_homed(bool homed) { homed_ = homed; }
  bool enabled() const { return homed_; }

  // Local buttons. In ERG a shift leaves ERG for manual at the current position.
  void shift(int direction) {
    if (mode_ == Mode::SIMULATION) {
      gear_ = std::clamp(gear_ + direction, -s_.gears, s_.gears);
      return;
    }
    if (mode_ == Mode::ERG) enter_manual_(position_);
    manual_ = clamp_(manual_ + direction * s_.manual_step);
  }
  void set_manual(float level) { enter_manual_(level); }

  // Zwift (FTMS) commands.
  void target_resistance(float level) { enter_manual_(s_.min_position + level / 100.0f * span_()); }
  void simulation(float grade) {
    if (!std::isfinite(grade)) return;
    grade_ = grade;
    mode_ = Mode::SIMULATION;
  }
  void target_power(float watts) {
    if (!std::isfinite(watts) || watts < 0) return;
    if (mode_ != Mode::ERG) {
      // Bumpless entry: regulate from where the actuator is now.
      integral_ = position_;
      mode_ = Mode::ERG;
    }
    target_power_ = watts;
  }
  // Zwift stopped or disconnected: hold the current load under local control.
  void control_stop() { enter_manual_(position_); }

  // Measurements from the power meter; NaN marks a lost source.
  void measurement(float watts, float cadence, uint32_t now) {
    if (!std::isfinite(watts)) { measured_ = false; return; }
    float dt = measured_ ? (now - measured_ms_) / 1000.0f : 0;
    float alpha = dt > 0 ? 1 - std::exp(-dt / s_.power_filter_s) : 1;
    power_ = measured_ ? power_ + alpha * (watts - power_) : watts;
    cadence_ = cadence;
    measured_ = true;
    measured_ms_ = now;
  }

  // Advances the controller; call periodically (e.g. every 250 ms).
  float update(uint32_t now) {
    float dt = updated_ ? std::min((now - updated_ms_) / 1000.0f, 1.0f) : 0;
    updated_ = true;
    updated_ms_ = now;
    switch (mode_) {
      case Mode::MANUAL: position_ = manual_; break;
      case Mode::SIMULATION: position_ = clamp_(s_.sim_flat + grade_ * s_.sim_gain + gear_ * s_.gear_step); break;
      case Mode::ERG: regulate_(dt, now); break;
    }
    return position();
  }

  float position() const { return homed_ ? position_ : NAN; }
  Mode mode() const { return mode_; }
  int gear() const { return gear_; }
  float grade() const { return grade_; }
  // Manual position in button presses from the minimum, and the press count
  // of the full range.
  int manual_level() const { return std::lround((manual_ - s_.min_position) / s_.manual_step); }
  int manual_levels() const { return std::lround(span_() / s_.manual_step); }
  float target_power() const { return mode_ == Mode::ERG ? target_power_ : NAN; }
  float filtered_power(uint32_t now) const { return fresh_(now) ? power_ : NAN; }
  // True while ERG holds position because feedback is missing or too slow.
  bool erg_holding() const { return mode_ == Mode::ERG && holding_; }

 private:
  float span_() const { return s_.max_position - s_.min_position; }
  float clamp_(float position) const { return std::clamp(position, s_.min_position, s_.max_position); }
  bool fresh_(uint32_t now) const { return measured_ && now - measured_ms_ <= s_.stale_ms; }
  void enter_manual_(float level) {
    mode_ = Mode::MANUAL;
    holding_ = false;
    manual_ = clamp_(std::isfinite(level) ? level : position_);
  }
  void regulate_(float dt, uint32_t now) {
    // No feedback or no pedalling: hold position and freeze the integrator.
    holding_ = !homed_ || !fresh_(now) || !std::isfinite(cadence_) || cadence_ < s_.erg_min_cadence;
    if (holding_ || dt <= 0) return;
    float error = target_power_ - power_;
    float integral = integral_ + s_.erg_ki * error * dt;
    float wanted = integral + s_.erg_kp * error;
    float step = s_.erg_rate * dt;
    float next = std::clamp(clamp_(wanted), position_ - step, position_ + step);
    // Anti-windup: integrate only while the output follows the regulator, or
    // when travel or rate limits act against the error.
    if (next == wanted || (next < wanted) != (error > 0)) integral_ = clamp_(integral);
    position_ = next;
  }

  Settings s_;
  Mode mode_{Mode::MANUAL};
  float position_, manual_, grade_{0}, target_power_{0}, integral_{0};
  float power_{0}, cadence_{NAN};
  int gear_{0};
  uint32_t measured_ms_{0}, updated_ms_{0};
  bool homed_{false}, measured_{false}, updated_{false}, holding_{false};
};
}  // namespace esphome::bike_controller
