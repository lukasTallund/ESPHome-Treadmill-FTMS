#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace esphome::bike_controller {
// Resistance controller core without hardware dependencies. Output is a
// target actuator position in percent of the calibrated travel; the motor
// package maps it to steps. All defaults are starting points for
// commissioning, not calibrated values.
// Virtual gears: Zwift's 24 virtual-shifting ratios (x10000), so local
// shifting and Zwift's gears are the same gearbox. On the flat, a gear's
// position is linear in log(ratio) between gear_low (gear 1) and gear_high
// (gear 24); with the resistance curve, each gear then adds about the same
// ratio of power. Simulation adds sim_gain per grade %.
constexpr int GEARS = 24;
constexpr uint16_t GEAR_RATIOS[GEARS] = {7500, 8700, 9900, 11100, 12300, 13800, 15300, 16800,
                                         18600, 20400, 22200, 24000, 26100, 28200, 30300, 32400,
                                         34900, 37400, 39900, 42400, 45400, 48400, 51400, 54900};
struct Settings {
  float min_position{0}, max_position{100};
  float gear_low{0}, gear_high{75};    // % at gear 1 and gear 24 on the flat
  float sim_gain{4};                   // % per grade %
  int start_gear{8};                   // Zwift's starting gear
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
                                                         manual_(settings.min_position),
                                                         gear_(std::clamp(settings.start_gear, 1, GEARS)) {}

  // The motor stays disabled (NaN output) until its position is known.
  void set_homed(bool homed) { homed_ = homed; }
  bool enabled() const { return homed_; }

  // Local buttons: one gear up or down. From a fixed position (ERG, a
  // resistance target, a stop) the shift starts at the nearest gear and
  // leaves ERG.
  void shift(int direction) {
    if (mode_ == Mode::ERG) enter_manual_(position_);
    if (fixed_) gear_ = nearest_gear_(position_ - (mode_ == Mode::SIMULATION ? grade_ * s_.sim_gain : 0));
    fixed_ = false;
    gear_ = std::clamp(gear_ + direction, 1, GEARS);
  }
  // Zwift's virtual shifting: its current gear ratio (e.g. 1.68 = gear 8).
  void set_gear_ratio(float ratio) {
    if (!(ratio > 0)) return;
    int best = 1;
    for (int g = 2; g <= GEARS; ++g)
      if (std::fabs(std::log(GEAR_RATIOS[g - 1] / 10000.0f / ratio)) <
          std::fabs(std::log(GEAR_RATIOS[best - 1] / 10000.0f / ratio))) best = g;
    gear_ = best;
    fixed_ = false;
  }
  void set_manual(float level) { enter_manual_(level); }
  // Flat-road position of a gear (1-24).
  float gear_position(int gear) const {
    gear = std::clamp(gear, 1, GEARS);
    float span = std::log(float(GEAR_RATIOS[GEARS - 1]) / GEAR_RATIOS[0]);
    return s_.gear_low + (s_.gear_high - s_.gear_low) * std::log(float(GEAR_RATIOS[gear - 1]) / GEAR_RATIOS[0]) / span;
  }

  // Zwift (FTMS) commands.
  void target_resistance(float level) { enter_manual_(s_.min_position + level / 100.0f * span_()); }
  void simulation(float grade) {
    if (!std::isfinite(grade)) return;
    grade_ = grade;
    if (mode_ != Mode::SIMULATION) fixed_ = false;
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
      case Mode::MANUAL: position_ = fixed_ ? manual_ : clamp_(gear_position(gear_)); break;
      case Mode::SIMULATION: position_ = clamp_(gear_position(gear_) + grade_ * s_.sim_gain); break;
      case Mode::ERG: regulate_(dt, now); break;
    }
    return position();
  }

  float position() const { return homed_ ? position_ : NAN; }
  Mode mode() const { return mode_; }
  int gear() const { return gear_; }
  // True while a fixed position (resistance target, stop) replaces the gear.
  bool fixed() const { return fixed_ && mode_ == Mode::MANUAL; }
  float grade() const { return grade_; }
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
    fixed_ = true;
    manual_ = clamp_(std::isfinite(level) ? level : position_);
  }
  int nearest_gear_(float flat_position) const {
    int best = 1;
    for (int g = 2; g <= GEARS; ++g)
      if (std::fabs(gear_position(g) - flat_position) < std::fabs(gear_position(best) - flat_position)) best = g;
    return best;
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
  int gear_;
  uint32_t measured_ms_{0}, updated_ms_{0};
  bool homed_{false}, measured_{false}, updated_{false}, holding_{false}, fixed_{false};
};
}  // namespace esphome::bike_controller
