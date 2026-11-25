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

// A magnetic brake that is nearly free at the slack end and steep around
// two thirds of the travel (about 10 W at 40 % and 200 W at 65 % at 80 rpm),
// with power growing with cadence to 1.25 (as measured on the real bike).
static float brake(float position, float cadence) {
  return std::pow(cadence / 80, 1.25f) * (5 + 600 / (1 + std::exp(-(position - 70) / 7)));
}

// A ride: the controller every 250 ms, the power meter at 1 Hz reporting the
// power of 1.5 s ago (pedal averaging) with a little noise.
struct Ride {
  Controller &c;
  uint32_t now{0};
  float cadence{85};
  float surge{1};  // the rider's extra power while spinning the flywheel up
  float history[8]{};
  float run(uint32_t ms) {
    for (uint32_t end = now + ms; now < end; now += 250) {
      for (int i = 7; i > 0; --i) history[i] = history[i - 1];
      history[0] = brake(c.position(), cadence) * surge;
      if (now % 1000 == 0) c.measurement(history[6] * (1 + 0.02f * std::sin(now * 0.0013f)), cadence, now);
      c.update(now);
    }
    return history[0];
  }
};

static void erg_tests() {
  Controller c;
  c.set_homed(true);
  c.set_manual(30);
  Ride ride{c};
  ride.run(5000);
  c.target_power(135);
  assert(c.mode() == Mode::ERG && c.target_power() == 135);
  // Settles from the untrained starting model, then stays without hunting.
  ride.run(30000);
  float low = 1e9, high = 0, start = c.position(), moved = 0;
  for (int i = 0; i < 60; ++i) {
    float watts = ride.run(1000);
    low = std::min(low, watts);
    high = std::max(high, watts);
    moved = std::max(moved, std::fabs(c.position() - start));
  }
  assert(low > 135 * 0.9f && high < 135 * 1.1f && moved < 2);

  // A step up settles within seconds; the model reaches the new region.
  c.target_power(250);
  ride.run(20000);
  assert(near(ride.run(1000), 250, 250 * 0.08f));
  // Back down: the model has seen this part, so it lands close at once and
  // corrects within a few settling steps.
  c.target_power(135);
  assert(near(ride.run(2000), 135, 135 * 0.3f));
  ride.run(8000);
  assert(near(ride.run(1000), 135, 135 * 0.1f));

  // Slower pedalling at the same target: the actuator follows the cadence
  // right away instead of waiting for the power to fall (once the recovery
  // after the drop from 250 W is over).
  ride.run(50000);
  float before = c.position();
  ride.cadence = 70;
  ride.run(1000);
  assert(c.position() > before + 1);
  ride.run(8000);
  assert(near(ride.run(1000), 135, 135 * 0.1f));
  ride.cadence = 85;
  ride.run(15000);

  // An interval starts: the rider spins up hard for a few seconds, the
  // pedals show the flywheel's share too. That is not the brake, so the
  // model keeps it and the resistance does not dive afterwards.
  c.target_power(250);
  ride.run(15000);
  float model_before = c.model_power(66, 80);
  // The same cadence swing without the surge, from the same state, is the
  // reference: the surge may not make the dip deeper.
  auto swing = [](Ride &r, float surge) {
    float lowest = 1e9;
    for (int i = 0; i < 10; ++i) {
      r.cadence = 85 + 2.5f * i;
      r.surge = surge;
      r.run(1000);
    }
    r.surge = 1;
    for (int i = 0; i < 20; ++i) {
      r.cadence = std::max(90.0f, r.cadence - 2);
      lowest = std::min(lowest, r.run(1000));
    }
    return lowest;
  };
  Controller twin = c;
  Ride twin_ride{twin, ride.now, ride.cadence, ride.surge};
  std::copy(std::begin(ride.history), std::end(ride.history), twin_ride.history);
  float reference = swing(twin_ride, 1);
  float lowest = swing(ride, 1.4f);
  assert(lowest > reference * 0.95f && c.model_power(66, 80) > model_before * 0.85f);
  ride.cadence = 85;
  c.target_power(135);
  ride.run(20000);

  // The learned model is rising and can be stored and restored.
  ErgModel model = c.erg_model();
  for (int i = 1; i < ERG_POINTS; ++i) assert(model.level[i] > model.level[i - 1]);
  assert(near(c.model_power(65, 80), brake(65, 80), brake(65, 80) * 0.25f));
  Controller fresh;
  assert(fresh.set_erg_model(model) && fresh.erg_model() == model);
  ErgModel broken = model;
  broken.level[4] = broken.level[3] - 1;
  assert(!fresh.set_erg_model(broken) && fresh.erg_model() == model);
  broken.level[4] = NAN;
  assert(!fresh.set_erg_model(broken));
  broken = model;
  broken.confidence[2] = 2;
  assert(!fresh.set_erg_model(broken));

  // Cadence drop: the regulator holds instead of pulling the cable harder.
  uint32_t now = ride.now;
  float held = c.position();
  for (int i = 0; i < 20; ++i, now += 250) {
    c.measurement(brake(c.position(), 20), 20, now);
    assert(c.update(now) == held && c.erg_holding());
  }
  // Stale power (no samples for > 3 s) also holds.
  uint32_t last = now;
  for (; now < last + 6000; now += 250) assert(c.update(now) == held);
  assert(c.erg_holding() && std::isnan(c.filtered_power(now)));
  c.measurement(NAN, NAN, now); // Source lost.
  assert(c.update(now) == held);
  ride.now = now;

  // An unreachable target saturates at full travel; what it learns there is
  // the real power, so a reachable target afterwards is found again quickly.
  c.target_power(1000);
  ride.run(30000);
  assert(c.position() == 100);
  c.target_power(150);
  ride.run(10000);
  assert(near(ride.run(1000), 150, 150 * 0.1f));

  // Local shifts do nothing in ERG: Zwift owns the target.
  float at_shift = c.update(ride.now);
  c.shift(-1);
  assert(c.mode() == Mode::ERG && c.target_power() == 150 && c.step() == 0 && c.update(ride.now) == at_shift);
  c.control_stop();  // Zwift stopped: back to the base mode, Manual
  assert(c.mode() == Mode::MANUAL && std::isnan(c.target_power()));
  c.control_stop();  // a stop outside ERG changes nothing
  assert(c.mode() == Mode::MANUAL);
  c.target_power(-1);
  assert(c.mode() == Mode::MANUAL);
}

// Riding Manual teaches the brake model: ERG afterwards lands on a new target
// right away instead of searching for it.
static void manual_learning_tests() {
  Controller c;
  c.set_homed(true);
  Ride ride{c};
  for (int level = 10; level <= 19; ++level) {
    c.set_manual(c.level_position(level));
    ride.run(12000);
  }
  // A level change restarts the settling: nothing is learned mid-move.
  uint32_t version = c.erg_model_version();
  c.shift(-1);
  ride.run(2000);
  assert(c.erg_model_version() == version);
  // Between two learned levels the model interpolates, so the first landing
  // can be off on the steepest part of the brake; one correction fixes it.
  for (float watts : {120.0f, 220.0f, 160.0f}) {
    c.target_power(watts);
    ride.run(3000);
    assert(near(ride.run(1000), watts, watts * 0.25f));
    ride.run(5000);
    assert(near(ride.run(1000), watts, watts * 0.08f));
  }
  // Without pedalling nothing is learned.
  ride.cadence = 0;
  version = c.erg_model_version();
  c.control_stop();
  ride.run(20000);
  assert(c.erg_model_version() == version);
}

// Short hard intervals as ridden on 2026-11-13: 30 s at 500 W spinning
// 100-110 rpm, 2.5 min at 125 W grinding 50-65 rpm. The slow rests must not
// teach the model wrong powers for the intervals: from the third interval on
// the power reaches the target within the interval.
static void interval_tests() {
  Controller c;
  c.set_homed(true);
  Ride ride{c};
  c.target_power(125);
  ride.cadence = 85;
  ride.run(180000);
  for (int i = 1; i <= 12; ++i) {
    c.target_power(500);
    float sum = 0;
    for (int s = 0; s < 30; ++s) {
      ride.cadence = std::min(110.0f, 95.0f + s);
      float p = ride.run(1000);
      if (s >= 15) sum += p;
    }
    // The model starts unlearned and the rests no longer pull the brake up
    // to the interval's positions, so the top is learned in the intervals.
    if (i >= 5) assert(near(sum / 15, 500, 50));
    c.target_power(125);
    float rest = 0;
    for (int s = 0; s < 150; ++s) {
      ride.cadence = s < 60 ? 50 : 65;
      float p = ride.run(1000);
      if (s >= 120) rest += p;
    }
    assert(near(rest / 30, 125, 20));
  }
}

// After an interval the rider's cadence collapses to 55 rpm. For the first
// 30 s the brake tightens only as far as 80 rpm would need; afterwards ERG holds
// the target again. A new rise of the target ends the recovery at once.
static void recovery_tests() {
  Controller c;
  c.set_homed(true);
  Ride ride{c};
  c.target_power(125);
  ride.cadence = 85;
  ride.run(180000);
  c.target_power(500);
  ride.cadence = 105;
  ride.run(30000);
  c.target_power(125);
  ride.run(3000);  // legs still spinning as the brake lets go
  ride.cadence = 55;
  ride.run(24000);
  // Set as if at 80 rpm: well below what 55 rpm would need.
  float recovering = c.position();
  ride.run(60000);
  assert(c.position() > recovering + 3);
  assert(near(ride.run(10000), 125, 20));
  // A rise inside the recovery is followed at the real cadence.
  c.target_power(500);
  ride.cadence = 105;
  ride.run(30000);
  c.target_power(125);
  ride.run(5000);
  float low = c.position();
  ride.cadence = 55;
  c.target_power(250);
  ride.run(15000);
  assert(near(ride.run(5000), 250, 40));
  assert(c.position() > low + 3);
}

int main() {
  manual_tests();
  simulation_tests();
  erg_tests();
  manual_learning_tests();
  interval_tests();
  recovery_tests();
  std::cout << "bike_controller_test passed\n";
}
