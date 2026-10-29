#include "esphome/components/bike_controller/controller.h"
#include <cassert>
#include <cmath>
#include <iostream>

using namespace esphome::bike_controller;

static bool near(float a, float b, float tolerance = 0.01f) { return std::fabs(a - b) <= tolerance; }

static void manual_tests() {
  Controller c;
  assert(std::isnan(c.update(0)) && !c.enabled()); // Actuator disabled until homed.
  c.set_homed(true);
  // Manual: 24 levels evenly over the travel, starting at level 1 (0 %).
  assert(c.mode() == Mode::MANUAL && c.level() == 1 && c.update(0) == 0 && c.step() == 1);
  assert(near(c.level_position(24), 100) && near(c.level_position(13), 100.0f * 12 / 23));
  c.shift(+1);
  c.shift(+1);
  assert(c.level() == 3 && near(c.update(100), 100.0f * 2 / 23));
  for (int i = 0; i < 30; ++i) c.shift(+1);
  assert(c.level() == 24 && c.update(200) == 100); // Clamped to the travel.
  for (int i = 0; i < 30; ++i) c.shift(-1);
  assert(c.level() == 1 && c.update(250) == 0);
  // Zwift's grade does not touch Manual, the default base mode.
  c.simulation(8);
  assert(c.mode() == Mode::MANUAL && c.base_mode() == Mode::MANUAL && c.update(260) == 0 && c.gear() == 8);
  // A Zwift resistance target and set_manual pick the nearest level.
  c.target_resistance(50);
  assert(c.mode() == Mode::MANUAL && c.level() == 13 && near(c.update(300), c.level_position(13)));
  c.set_manual(-20);
  assert(c.level() == 1 && c.update(350) == 0);
  c.set_homed(false);
  assert(std::isnan(c.update(400)));
}

static void simulation_tests() {
  Controller c;
  c.set_homed(true);
  // Zwift's gearbox: gear 1 at 0 %, gear 24 at 75 %, gear 8 to start.
  assert(near(c.gear_position(1), 0) && near(c.gear_position(24), 75) && near(c.gear_position(8), 30.39f));
  for (int g = 2; g <= GEARS; ++g) assert(c.gear_position(g) > c.gear_position(g - 1));
  // Simulation is selected locally; then Zwift's grade applies.
  c.set_base_mode(Mode::SIMULATION);
  assert(c.mode() == Mode::SIMULATION && c.gear() == 8 && c.step() == 8);
  c.simulation(2.5f);
  assert(near(c.update(0), c.gear_position(8) + 10)); // + 2.5 % * 4
  c.shift(+1);
  assert(c.gear() == 9 && c.level() == 1 && near(c.update(100), c.gear_position(9) + 10));
  for (int i = 0; i < 30; ++i) c.shift(-1);
  assert(c.gear() == 1 && near(c.update(200), 10));
  c.simulation(-5); // downhill below gear 1: clamped at the slack end
  assert(c.update(300) == 0);
  c.simulation(30);
  assert(c.update(400) == 100);
  c.simulation(NAN);
  assert(c.mode() == Mode::SIMULATION && c.update(500) == 100);
  // Zwift's virtual shifting sets the gear from its ratio.
  c.set_gear_ratio(1.68f);
  assert(c.gear() == 8);
  c.set_gear_ratio(2.0f);
  assert(c.gear() == 10); // nearest ratio 2.04
  c.set_gear_ratio(0);
  assert(c.gear() == 10);
  // A test grade without Zwift.
  c.set_grade(0);
  assert(near(c.update(550), c.gear_position(10)));
  // Back to Manual: the level nearest the current load; the gear is kept.
  float load = c.update(600);
  c.set_base_mode(Mode::MANUAL);
  assert(c.mode() == Mode::MANUAL && std::fabs(c.update(700) - load) <= 100.0f / 23 / 2 + 0.01f);
  c.set_base_mode(Mode::SIMULATION);
  assert(c.mode() == Mode::SIMULATION && c.gear() == 10);
  // ERG from Simulation; Zwift's ERG toggle off (simulation parameters) returns.
  c.target_power(200);
  assert(c.mode() == Mode::ERG);
  c.simulation(1);
  assert(c.mode() == Mode::SIMULATION && c.gear() == 10 && c.grade() == 1);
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

  // Local shifts do nothing in ERG: Zwift owns the target.
  float at_shift = c.update(now);
  c.shift(-1);
  assert(c.mode() == Mode::ERG && c.target_power() == 150 && c.step() == 0 && c.update(now) == at_shift);
  c.control_stop();  // Zwift stopped: back to the base mode, Manual
  assert(c.mode() == Mode::MANUAL && std::isnan(c.target_power()));
  c.control_stop();  // a stop outside ERG changes nothing
  assert(c.mode() == Mode::MANUAL);
  c.target_power(-1);
  assert(c.mode() == Mode::MANUAL);
}

int main() {
  manual_tests();
  simulation_tests();
  erg_tests();
  std::cout << "bike_controller_test passed\n";
}
