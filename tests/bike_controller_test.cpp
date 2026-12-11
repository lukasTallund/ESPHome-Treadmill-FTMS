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
  void update_only() { c.update(now); }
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

// A model `factor` times the brake: the starting model is fitted to the
// bike, so ERG starts close and learns the rest slowly.
static ErgModel about(float factor) {
  ErgModel m;
  for (int i = 0; i < ERG_POINTS; ++i) {
    m.level[i] = std::log(brake(i * ERG_STEP, 80) * factor);
    m.confidence[i] = 1;
  }
  return m;
}

static void erg_tests() {
  Controller c;
  c.set_homed(true);
  assert(c.set_erg_model(about(1.15f)));
  c.set_manual(30);
  Ride ride{c};
  ride.run(5000);
  c.target_power(135);
  assert(c.mode() == Mode::ERG && c.target_power() == 135);
  // Settles from a model 15 % off, then stays without hunting.
  ride.run(60000);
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
  ride.run(40000);
  assert(near(ride.run(1000), 250, 250 * 0.08f));
  // Back down: the model has seen this part, so it lands close at once and
  // corrects within a few settling steps.
  c.target_power(135);
  assert(near(ride.run(2000), 135, 135 * 0.3f));
  ride.run(30000);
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
  broken = model;
  broken.samples[2] = -1;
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
  ride.run(40000);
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

// Only ERG teaches the model: Manual at any level leaves it alone.
static void manual_learning_tests() {
  Controller c;
  c.set_homed(true);
  Ride ride{c};
  uint32_t version = c.erg_model_version();
  for (int level = 5; level <= 19; ++level) {
    c.set_manual(c.level_position(level));
    ride.cadence = 55 + level * 2;
    ride.run(12000);
  }
  assert(c.erg_model_version() == version);
}

// An interval ends: the brake lets go while the flywheel carries the legs,
// and for a few seconds the pedals show a fraction of the brake's power
// even though cadence and power look steady (2026-12-06: 37 W at 100 rpm
// where the brake gives about 100 W). Nothing is learned from that.
static void interval_end_tests() {
  Controller c;
  c.set_homed(true);
  assert(c.set_erg_model(about(1.0f)));
  Ride ride{c};
  ride.cadence = 98;
  c.target_power(185);
  ride.run(60000);
  ErgModel before = c.erg_model();
  c.target_power(70);
  ride.surge = 0.35f;
  ride.run(9000);
  ride.surge = 1;
  for (int i = 0; i < ERG_POINTS; ++i) assert(std::fabs(c.erg_model().level[i] - before.level[i]) < 0.02f);
  ride.run(30000);
  assert(near(ride.run(1000), 70, 70 * 0.1f));
}

// Short hard intervals as ridden on 2026-11-13: 30 s at 500 W spinning
// 100-110 rpm, 2.5 min at 125 W grinding 50-65 rpm. The slow rests must not
// teach the model wrong powers for the intervals: from the third interval on
// the power reaches the target within the interval.
static void interval_tests() {
  Controller c;
  c.set_homed(true);
  assert(c.set_erg_model(about(1.2f)));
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
    // The model starts 20 % off and the rests do not pull the brake up to
    // the interval's positions, so the top is learned in the intervals.
    if (i >= 2) assert(near(sum / 15, 500, 50));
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
  assert(c.set_erg_model(about(1.1f)));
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

// A new target with the model 20 % off there: the trim brings the power to
// the target within seconds of the cadence settling, without waiting for the
// model, and is not stored in it.
static void trim_tests() {
  Controller c;
  c.set_homed(true);
  assert(c.set_erg_model(about(0.8f)));
  Ride ride{c};
  c.set_manual(60);
  ride.cadence = 85;
  ride.run(5000);
  c.target_power(250);  // the model is learned only after 15 s
  float first = ride.run(4000);
  assert(first > 250 * 1.12f);
  ride.run(11000);
  assert(near(ride.run(1000), 250, 250 * 0.06f));
  assert(c.erg_trim() > 0.1f);  // the brake gives more than the model says
  // A target jump starts the trim again: it belongs to the old position.
  c.target_power(130);
  ride.update_only();
  assert(c.erg_trim() == 0);
}

// Out of a hard step the legs ease off and the power dips below the brake
// for some 10 s. The trim waits that out after a jump down; trimming the dip
// away left the brake too heavy once the legs came back.
static void step_down_tests() {
  Controller c;
  c.set_homed(true);
  assert(c.set_erg_model(about(1.0f)));
  Ride ride{c};
  ride.cadence = 85;
  c.target_power(230);
  ride.run(60000);
  c.target_power(155);
  ride.surge = 0.75f;
  ride.run(10000);
  assert(c.erg_trim() == 0);
  ride.surge = 1;
  float highest = 0;
  for (int i = 0; i < 20; ++i) highest = std::max(highest, ride.run(1000));
  assert(highest < 155 * 1.08f);
  // Up steps still trim early.
  c.target_power(230);
  ride.run(6000);
  assert(c.erg_trim() != 0);
}

// A point with many steady measurements moves slowly: one ride at a power
// the brake suddenly gives 25 % more of moves the model a little, the trim
// takes the rest at once.
static void settled_learning_tests() {
  Controller c;
  c.set_homed(true);
  assert(c.set_erg_model(about(1.0f)));
  Ride ride{c};
  c.target_power(200);
  ride.cadence = 85;
  ride.run(600000);  // ten minutes: about 150 steady measurements
  float learned = c.model_power(c.position(), 80);
  ride.surge = 1.25f;
  ride.run(60000);
  assert(c.model_power(c.position(), 80) < learned * 1.25f * 0.9f);  // not learned in a minute
  assert(near(ride.run(1000), 200, 200 * 0.06f));                      // but the power is right
}

// Riding the middle of the travel moves the far end of the starting model
// only a little: the starting model was measured there too.
static void far_end_tests() {
  Settings s;
  for (int i = 0; i < 11; ++i) s.erg_model[i] = brake(i * 10.0f, 80) * 1.2f;
  Controller c(s);
  c.set_homed(true);
  float top = c.model_power(100, 80);
  Ride ride{c};
  c.target_power(150);
  ride.run(600000);
  assert(c.model_power(c.position(), 80) < brake(c.position(), 80) * 1.08f);  // learned where ridden
  assert(c.model_power(100, 80) > top * 0.95f);                              // the top holds
}

// A wider range: Manual's levels and ERG move into it, the model stays, and
// ERG reaches powers past the calibrated end.
static void range_tests() {
  Controller c;
  c.set_homed(true);
  assert(!c.set_range(-5, 100) && !c.set_range(0, 150) && !c.set_range(50, 55));
  assert(c.set_erg_model(about(1.0f)));
  ErgModel before = c.erg_model();
  assert(c.set_range(15, 125));
  assert(c.erg_model() == before);
  assert(c.level() == 1 && near(c.update(0), 15) && near(c.level_position(24), 125));
  Ride ride{c};
  ride.cadence = 90;
  c.target_power(brake(100, 90) * 0.95f);  // just under the calibrated end
  ride.run(30000);
  c.target_power(brake(118, 90));           // only reachable past it
  ride.run(30000);
  assert(c.position() > 110 && near(ride.run(1000), brake(118, 90), brake(118, 90) * 0.06f));
  c.target_power(1);                        // the bottom of the range
  ride.run(10000);
  assert(near(c.position(), 15));
  assert(c.set_range(0, 100));
  ride.run(10000);
  assert(c.position() <= 100);
}

// A model from the 21-point firmware carries over; the new points past
// 100 % follow the starting model's rise.
static void model_prefix_tests() {
  Controller c;
  ErgModel m = about(1.0f);
  assert(c.set_erg_model_prefix(m.level.data(), m.confidence.data(), m.samples.data(), 21));
  for (int i = 0; i < 21; ++i) assert(c.erg_model().level[i] == m.level[i]);
  for (int i = 1; i < ERG_POINTS; ++i) assert(c.erg_model().level[i] > c.erg_model().level[i - 1]);
  m.level[5] = NAN;
  assert(!c.set_erg_model_prefix(m.level.data(), m.confidence.data(), m.samples.data(), 21));
}

int main() {
  manual_tests();
  simulation_tests();
  erg_tests();
  manual_learning_tests();
  interval_end_tests();
  interval_tests();
  recovery_tests();
  trim_tests();
  step_down_tests();
  settled_learning_tests();
  far_end_tests();
  range_tests();
  model_prefix_tests();
  std::cout << "bike_controller_test passed\n";
}
