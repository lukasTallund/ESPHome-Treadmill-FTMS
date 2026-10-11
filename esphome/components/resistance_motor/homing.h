#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace esphome::resistance_motor {
// Coordinates: steps from the slack-cable stop, positive adds resistance
// (invert the driver's DIR pin if needed). Homing drives towards the stop,
// which releases the cable, so it never pulls unexpectedly.
struct HomingSettings {
  int32_t travel_steps{4000};      // stop to maximum resistance (100 %)
  int32_t clearance_steps{200};    // 0 % position, away from the stop
  int32_t release_steps{400};      // first move away so the seek starts with room to accelerate
  int32_t max_seek_steps{6000};    // no trigger within this distance: fault
  uint32_t blanking_ms{300};       // ignore stall pulses while accelerating
  uint32_t timeout_ms{30000};
};

enum class State : uint8_t { UNHOMED, RELEASE, SEEK, BACKOFF, HOMED, FAULT };

// What the motor should do now.
struct Command {
  bool enable;          // driver output stage on
  bool homing_current;  // reduced current while seeking the stop
  bool set_zero;        // declare the current position as the stop (0)
  bool has_target;
  int32_t target;
};

class Homing {
 public:
  explicit Homing(const HomingSettings &settings = {}) : s_(settings) {}

  void start(int32_t position, uint32_t now) {
    started_ms_ = now;
    state_ = State::RELEASE;
    release_target_ = position + s_.release_steps;
  }
  // Lost position (driver fault, unexpected stop switch, restart).
  void invalidate() { if (state_ == State::HOMED) state_ = State::UNHOMED; }
  void fault() { state_ = State::FAULT; }

  // position: current step count; at_target: the stepper reached its target;
  // stalled: StallGuard (DIAG) fired since the last call; at_stop: the home
  // switch is pressed now.
  Command update(int32_t position, bool at_target, bool stalled, bool at_stop, uint32_t now) {
    bool busy = state_ == State::RELEASE || state_ == State::SEEK || state_ == State::BACKOFF;
    if (busy && now - started_ms_ > s_.timeout_ms) state_ = State::FAULT;
    switch (state_) {
      case State::RELEASE:
        if (at_target && position == release_target_) {
          // Switch still pressed after moving away: stuck switch or wrong direction.
          if (at_stop) {
            state_ = State::FAULT;
            return {false, false, false, false, 0};
          }
          state_ = State::SEEK;
          seek_start_ = position;
          seek_ms_ = now;
          return {true, true, false, true, position - s_.max_seek_steps};
        }
        return {true, false, false, true, release_target_};
      case State::SEEK:
        // The switch is trusted immediately; stall pulses only after acceleration.
        if (at_stop || (stalled && now - seek_ms_ >= s_.blanking_ms)) {
          state_ = State::BACKOFF;
          return {true, false, true, true, s_.clearance_steps};
        }
        if (seek_start_ - position >= s_.max_seek_steps || at_target) {
          state_ = State::FAULT;
          return {false, false, false, false, 0};
        }
        return {true, true, false, true, seek_start_ - s_.max_seek_steps};
      case State::BACKOFF:
        if (at_target && position == s_.clearance_steps) state_ = State::HOMED;
        return {true, false, false, true, s_.clearance_steps};
      case State::HOMED:
        return {true, false, false, false, 0};
      default:
        return {false, false, false, false, 0};
    }
  }

  // Maps the controller's 0-100 % to steps; NaN holds the current target.
  int32_t target_for(float percent) const {
    float clamped = std::clamp(percent, 0.0f, 100.0f);
    return s_.clearance_steps + static_cast<int32_t>(std::lround(clamped / 100.0f * (s_.travel_steps - s_.clearance_steps)));
  }
  float percent_at(int32_t position) const {
    return (position - s_.clearance_steps) * 100.0f / (s_.travel_steps - s_.clearance_steps);
  }
  // Full resistance (100 %) in steps from the stop, e.g. from calibration;
  // kept beyond the clearance so 0 % and 100 % stay distinct.
  void set_travel(int32_t steps) { s_.travel_steps = std::max(steps, s_.clearance_steps + 1); }
  int32_t travel() const { return s_.travel_steps; }
  int32_t max_seek() const { return s_.max_seek_steps; }
  State state() const { return state_; }
  bool homed() const { return state_ == State::HOMED; }

 private:
  HomingSettings s_;
  State state_{State::UNHOMED};
  int32_t release_target_{0}, seek_start_{0};
  uint32_t started_ms_{0}, seek_ms_{0};
};
}  // namespace esphome::resistance_motor
