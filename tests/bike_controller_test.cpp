#include "esphome/components/bike_controller/controller.h"
#include <cassert>
#include <cmath>
#include <iostream>

using namespace esphome::bike_controller;

static bool near(float a, float b, float tolerance = 0.01f) { return std::fabs(a - b) <= tolerance; }

static void mode_tests() {
  Controller c;
  assert(std::isnan(c.update(0)) && !c.enabled()); // Motor disabled until homed.
  c.set_homed(true);
  assert(c.update(0) == 0 && c.mode() == Mode::MANUAL);
  c.shift(+1);
  c.shift(+1);
  assert(c.update(100) == 10);
  for (int i = 0; i < 30; ++i) c.shift(+1);
  assert(c.update(200) == 100); // Clamped to the calibrated travel.
  c.set_manual(-20);
  assert(c.update(300) == 0);
  c.target_resistance(50);
  assert(c.update(400) == 50 && c.mode() == Mode::MANUAL);

  c.simulation(2.5f);
  assert(c.mode() == Mode::SIMULATION && c.update(500) == 40); // 30 + 2.5 * 4
  c.shift(+1);
  assert(c.update(600) == 44 && c.gear() == 1); // Shifting changes the local gear, not the grade.
  for (int i = 0; i < 20; ++i) c.shift(-1);
  assert(c.gear() == -10 && c.update(700) == 0);
  c.simulation(30);
  assert(c.update(800) == 100);
  c.simulation(NAN);
  assert(c.mode() == Mode::SIMULATION && c.update(900) == 100);
  c.control_stop(); // Zwift gone: hold the current load locally.
  assert(c.mode() == Mode::MANUAL && c.update(1000) == 100);
  c.set_homed(false);
  assert(std::isnan(c.update(1100)));
}

// Simple bike: power proportional to position and cadence.
static float plant(float position, float cadence) { return position * cadence * 0.05f; }

static void erg_tests() {
  Controller c;
  c.set_homed(true);
  c.set_manual(20);
  uint32_t now = 0;
  c.update(now);
  c.target_power(200);
  assert(c.mode() == Mode::ERG && c.target_power() == 200);
  float peak = 0, previous = c.position();
  for (; now <= 60000; now += 250) {
    if (now % 1000 == 0) c.measurement(plant(c.position(), 90), 90, now); // Power meter at 1 Hz.
    float position = c.update(now);
    assert(std::fabs(position - previous) <= 10 * 0.25f + 1e-4f); // Rate limited.
    previous = position;
    peak = std::max(peak, plant(position, 90));
    if (now == 15000) assert(near(plant(position, 90), 200, 10)); // Settles within seconds.
  }
  float settled = plant(c.position(), 90);
  assert(near(settled, 200, 5));
  assert(peak < 240); // No large overshoot.

  // Cadence drop: the regulator holds instead of pulling the cable harder.
  float held = c.position();
  for (int i = 0; i < 20; ++i, now += 250) {
    c.measurement(plant(c.position(), 20), 20, now);
    assert(c.update(now) == held && c.erg_holding());
  }
  // Stale power (no samples for > 3 s) also holds.
  uint32_t last = now;
  for (; now < last + 6000; now += 250) assert(c.update(now) == held);
  assert(c.erg_holding() && std::isnan(c.filtered_power(now)));
  c.measurement(NAN, NAN, now); // Source lost.
  assert(c.update(now) == held);

  // Unreachable target saturates at max travel without integrator windup:
  // a reachable target afterwards recovers within a few seconds.
  c.target_power(1000);
  for (int i = 0; i < 240; ++i, now += 250) {
    c.measurement(plant(c.position(), 60), 60, now);
    c.update(now);
  }
  assert(c.position() == 100);
  c.target_power(150);
  for (int i = 0; i < 40; ++i, now += 250) {
    c.measurement(plant(c.position(), 60), 60, now);
    c.update(now);
  }
  assert(c.position() < 100 && plant(c.position(), 60) < 300);

  // A local shift leaves ERG for manual at the current position.
  float at_shift = c.update(now);
  c.shift(-1);
  assert(c.mode() == Mode::MANUAL && std::isnan(c.target_power()) && near(c.update(now), at_shift - 5));
  c.target_power(-1);
  assert(c.mode() == Mode::MANUAL);
}

int main() {
  mode_tests();
  erg_tests();
  std::cout << "bike_controller_test passed\n";
}
