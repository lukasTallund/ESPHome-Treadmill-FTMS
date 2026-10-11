#include "esphome/components/resistance_motor/homing.h"
#include <cassert>
#include <iostream>

using namespace esphome::resistance_motor;

// Minimal motion model: the motor moves towards its target at a fixed rate
// and cannot pass the physical stop at -stop_offset.
struct Rig {
  Homing homing;
  int32_t position{0}, target{0}, stop{-1000};
  bool enabled{false}, homing_current{false};
  uint32_t now{0};
  Command step(bool stalled = false, bool at_stop = false, int32_t speed = 40) {
    auto command = homing.update(position, position == target, stalled, at_stop, now);
    enabled = command.enable;
    homing_current = command.homing_current;
    if (command.set_zero) { stop -= position; target -= position; position = 0; }
    if (command.has_target) target = command.target;
    if (enabled) {
      int32_t move = std::clamp(target - position, -speed, speed);
      position = std::max(position + move, stop);
    }
    now += 10;
    return command;
  }
};

static void homing_tests() {
  HomingSettings settings;  // travel 4000, clearance 200, release 400, seek 6000, blanking 300 ms
  {
    Rig rig{Homing(settings)};
    assert(!rig.homing.homed() && !rig.step().enable);  // Not homed: driver off, no motion.
    rig.homing.start(rig.position, rig.now);
    // Release: away from the stop first, at normal current.
    while (rig.homing.state() == State::RELEASE) {
      auto command = rig.step();
      assert(command.homing_current == (rig.homing.state() == State::SEEK));  // Reduced only once seeking.
    }
    assert(rig.position >= 400 - 40 && rig.homing.state() == State::SEEK);  // Released 400 steps, seeking back.
    // Seek at homing current until the motor stalls at the stop.
    while (rig.position > rig.stop) assert(rig.step().homing_current);
    rig.now += 300;
    rig.step(true);
    assert(rig.homing.state() == State::BACKOFF && rig.stop == 0);  // Zero declared exactly at the stop.
    while (rig.homing.state() == State::BACKOFF) rig.step();
    assert(rig.homing.homed() && rig.position == 200 && rig.enabled);
    assert(rig.homing.target_for(0) == 200 && rig.homing.target_for(100) == 4000 && rig.homing.target_for(50) == 2100);
    assert(rig.homing.target_for(150) == 4000 && rig.homing.target_for(-5) == 200);
    assert(rig.homing.percent_at(2100) == 50);
    rig.homing.set_travel(2200);  // calibrated at runtime
    assert(rig.homing.travel() == 2200 && rig.homing.target_for(100) == 2200 && rig.homing.target_for(50) == 1200);
    rig.homing.set_travel(100);   // never at or below the clearance
    assert(rig.homing.travel() == 201);
    rig.homing.set_travel(4000);
    rig.homing.invalidate();  // e.g. driver reset
    assert(rig.homing.state() == State::UNHOMED && !rig.step().enable);
  }
  {
    // Stall pulses during acceleration (blanking) are ignored.
    Rig rig{Homing(settings)};
    rig.homing.start(0, 0);
    while (rig.homing.state() == State::RELEASE) rig.step();
    rig.step(true);
    assert(rig.homing.state() == State::SEEK);
    // The stop switch is trusted immediately.
    rig.step(false, true);
    assert(rig.homing.state() == State::BACKOFF);
  }
  {
    // No trigger within max_seek_steps (broken DIAG wire, threshold too low): fault, driver off.
    Rig rig{Homing(settings)};
    rig.stop = -100000;
    rig.homing.start(0, 0);
    Command command{};
    while (rig.homing.state() != State::FAULT && rig.now < 100000) command = rig.step(false, false, 100);
    assert(rig.homing.state() == State::FAULT && !command.enable && rig.position >= -5700);
    rig.homing.start(rig.position, rig.now);  // A new attempt is allowed after a fault.
    assert(rig.homing.state() == State::RELEASE);
  }
  {
    // Switch still pressed after releasing: stuck switch or reversed direction.
    Rig rig{Homing(settings)};
    rig.homing.start(0, 0);
    while (rig.homing.state() == State::RELEASE) rig.step(false, true);
    assert(rig.homing.state() == State::FAULT);
  }
  {
    // Timeout (motor not moving at all, e.g. disconnected).
    HomingSettings short_timeout = settings;
    short_timeout.timeout_ms = 1000;
    Rig rig{Homing(short_timeout)};
    rig.homing.start(0, 0);
    while (rig.now < 2000) rig.step(false, false, 0);
    assert(rig.homing.state() == State::FAULT);
  }
}

int main() {
  homing_tests();
  std::cout << "resistance_motor_test passed\n";
}
