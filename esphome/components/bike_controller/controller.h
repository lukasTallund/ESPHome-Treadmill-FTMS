#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace esphome::bike_controller {
// Resistance controller core without hardware dependencies. Output is a
// target actuator position in percent of the calibrated travel; the actuator
// package maps it to pulses or steps. All defaults are starting points for
// commissioning, not calibrated values.
//
// Three modes, each with its own state:
// - Manual: LEVELS resistance levels, evenly spaced over the travel; local
//   buttons step one level. Used without Zwift.
// - Simulation: Zwift's grade on top of a gear. The gearbox is Zwift's 24
//   virtual-shifting ratios (x10000): on the flat a gear's position is linear
//   in log(ratio) between gear_low (gear 1) and gear_high (gear 24), and each
//   grade % adds sim_gain. Local buttons shift gears; Zwift's virtual
//   shifting can set the gear from its ratio instead.
// - ERG: a PI regulator follows Zwift's power target; local buttons do
//   nothing, so they cannot fight Zwift.
// The base mode, Manual or Simulation, is chosen locally (Manual by default).
// Zwift's power target switches to ERG; when Zwift leaves ERG (it sends
// simulation parameters instead, or stops) the base mode returns. Zwift's
// grade is applied only in Simulation.
constexpr int LEVELS = 24;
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
                                                         gear_(std::clamp(settings.start_gear, 1, GEARS)) {}

  // The actuator stays disabled (NaN output) until its position is known.
  void set_homed(bool homed) { homed_ = homed; }
  bool enabled() const { return homed_; }

  // Local buttons: one level (Manual) or one gear (Simulation); ignored in ERG.
  void shift(int direction) {
    if (mode_ == Mode::MANUAL) level_ = std::clamp(level_ + direction, 1, LEVELS);
    else if (mode_ == Mode::SIMULATION) gear_ = std::clamp(gear_ + direction, 1, GEARS);
  }
  // Zwift's virtual shifting: its current gear ratio (e.g. 1.68 = gear 8).
  void set_gear_ratio(float ratio) {
    if (!(ratio > 0)) return;
    int best = 1;
    for (int g = 2; g <= GEARS; ++g)
      if (std::fabs(std::log(GEAR_RATIOS[g - 1] / 10000.0f / ratio)) <
          std::fabs(std::log(GEAR_RATIOS[best - 1] / 10000.0f / ratio))) best = g;
    gear_ = best;
  }
  // Position of a Manual level (1-LEVELS).
  float level_position(int level) const {
    return s_.min_position + span_() * (std::clamp(level, 1, LEVELS) - 1) / (LEVELS - 1);
  }
  // Flat-road position of a gear (1-GEARS).
  float gear_position(int gear) const {
    gear = std::clamp(gear, 1, GEARS);
    float span = std::log(float(GEAR_RATIOS[GEARS - 1]) / GEAR_RATIOS[0]);
    return s_.gear_low + (s_.gear_high - s_.gear_low) * std::log(float(GEAR_RATIOS[gear - 1]) / GEAR_RATIOS[0]) / span;
  }

  // Manual at the level nearest to a position (%); NaN keeps the current load.
  void set_manual(float position) { enter_manual_(position); }
  // The base mode (MANUAL or SIMULATION); takes effect now unless in ERG.
  void set_base_mode(Mode base) {
    if (base == Mode::ERG) return;
    base_ = base;
    if (mode_ != Mode::ERG) enter_base_();
  }
  Mode base_mode() const { return base_; }
  // Grade for Simulation without Zwift (testing); Zwift's grade overrides it.
  void set_grade(float grade) { if (std::isfinite(grade)) grade_ = grade; }

  // Zwift (FTMS) commands.
  void target_resistance(float level) { enter_manual_(s_.min_position + level / 100.0f * span_()); }
  void simulation(float grade) {
    set_grade(grade);
    if (mode_ == Mode::ERG) enter_base_();  // Zwift's ERG toggle went off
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
  // Zwift stopped or disconnected: back to the base mode.
  void control_stop() { if (mode_ == Mode::ERG) enter_base_(); }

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
      case Mode::MANUAL: position_ = clamp_(level_position(level_)); break;
      case Mode::SIMULATION: position_ = clamp_(gear_position(gear_) + grade_ * s_.sim_gain); break;
      case Mode::ERG: regulate_(dt, now); break;
    }
    return position();
  }

  float position() const { return homed_ ? position_ : NAN; }
  Mode mode() const { return mode_; }
  int level() const { return level_; }
  int gear() const { return gear_; }
  // The step the buttons move in the current mode: level or gear (0 in ERG).
  int step() const { return mode_ == Mode::MANUAL ? level_ : mode_ == Mode::SIMULATION ? gear_ : 0; }
  float grade() const { return grade_; }
  float target_power() const { return mode_ == Mode::ERG ? target_power_ : NAN; }
  float filtered_power(uint32_t now) const { return fresh_(now) ? power_ : NAN; }
  // True while ERG holds position because feedback is missing or too slow.
  bool erg_holding() const { return mode_ == Mode::ERG && holding_; }

 private:
  float span_() const { return s_.max_position - s_.min_position; }
  float clamp_(float position) const { return std::clamp(position, s_.min_position, s_.max_position); }
  bool fresh_(uint32_t now) const { return measured_ && now - measured_ms_ <= s_.stale_ms; }
  // Manual continues at about the current load; Simulation keeps its gear.
  void enter_base_() {
    holding_ = false;
    if (base_ == Mode::SIMULATION) mode_ = Mode::SIMULATION;
    else if (mode_ != Mode::MANUAL) enter_manual_(position_);
  }
  void enter_manual_(float position) {
    mode_ = Mode::MANUAL;
    holding_ = false;
    if (!std::isfinite(position)) position = position_;
    level_ = 1 + static_cast<int>(std::lround((clamp_(position) - s_.min_position) / span_() * (LEVELS - 1)));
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
  Mode mode_{Mode::MANUAL}, base_{Mode::MANUAL};
  float position_, grade_{0}, target_power_{0}, integral_{0};
  float power_{0}, cadence_{NAN};
  int level_{1}, gear_;
  uint32_t measured_ms_{0}, updated_ms_{0};
  bool homed_{false}, measured_{false}, updated_{false}, holding_{false};
};
}  // namespace esphome::bike_controller
