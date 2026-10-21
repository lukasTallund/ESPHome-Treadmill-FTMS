#include "esphome/components/bike_controller/controller.h"
#include <cassert>
#include <cmath>
#include <iostream>

using namespace esphome::bike_controller;

static bool near(float a, float b, float tolerance = 0.01f) { return std::fabs(a - b) <= tolerance; }

static int nearest(const Controller &c, float position) {
  int best = 1;
  for (int g = 2; g <= GEARS; ++g)
    if (std::fabs(c.gear_position(g) - position) < std::fabs(c.gear_position(best) - position)) best = g;
  return best;
}

static void mode_tests() {
  Controller c;
  assert(std::isnan(c.update(0)) && !c.enabled()); // Motor disabled until homed.
  c.set_homed(true);
  // Zwift's gearbox: gear 1 at 0 %, gear 24 at 75 %, gear 8 to start.
  assert(near(c.gear_position(1), 0) && near(c.gear_position(24), 75) && near(c.gear_position(8), 30.39f));
  assert(c.gear() == 8 && near(c.update(0), c.gear_position(8)) && c.mode() == Mode::MANUAL);
  // Equal ratio steps: the same position step between any two neighbours of equal ratio.
  for (int g = 2; g <= GEARS; ++g) assert(c.gear_position(g) > c.gear_position(g - 1));
  c.shift(+1);
  c.shift(+1);
  assert(c.gear() == 10 && near(c.update(100), c.gear_position(10)));
  for (int i = 0; i < 30; ++i) c.shift(+1);
  assert(c.gear() == 24 && near(c.update(200), 75)); // Top gear on the flat.
  c.set_manual(-20);
  assert(c.update(300) == 0 && c.fixed());
  c.target_resistance(50);
  assert(c.update(400) == 50 && c.mode() == Mode::MANUAL);
  c.shift(+1); // From a fixed position: the nearest gear, then up.
  assert(!c.fixed() && c.gear() == nearest(c, 50) + 1 && near(c.update(450), c.gear_position(c.gear())));

  c.simulation(2.5f);
  int gear = c.gear();
  assert(c.mode() == Mode::SIMULATION && near(c.update(500), c.gear_position(gear) + 10)); // + 2.5 * 4
  c.shift(+1);
  assert(c.gear() == gear + 1 && near(c.update(600), c.gear_position(gear + 1) + 10));
  for (int i = 0; i < 30; ++i) c.shift(-1);
  assert(c.gear() == 1 && near(c.update(700), 10));
  // Zwift's virtual shifting sets the gear from its ratio.
  c.set_gear_ratio(1.68f);
  assert(c.gear() == 8);
  c.set_gear_ratio(2.0f);
  assert(c.gear() == 10); // nearest ratio 2.04
  c.set_gear_ratio(0);
  assert(c.gear() == 10);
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

  // A local shift leaves ERG for the gear below the current position.
  float at_shift = c.update(now);
  c.shift(-1);
  int below = std::max(1, nearest(c, at_shift) - 1);
  assert(c.mode() == Mode::MANUAL && std::isnan(c.target_power()) && near(c.update(now), c.gear_position(below)));
  c.target_power(-1);
  assert(c.mode() == Mode::MANUAL);
}

int main() {
  mode_tests();
  erg_tests();
  std::cout << "bike_controller_test passed\n";
}
