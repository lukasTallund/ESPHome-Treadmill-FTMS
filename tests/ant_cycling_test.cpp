#include "esphome/components/ant_cycling/ant_cycling.h"
#include <cassert>
#include <cmath>
#include <iostream>
namespace esphome { uint32_t test_clock_ms = 0; }

using esphome::cycling_data::Bytes;
using esphome::cycling_data::CrankSynthesizer;
using esphome::cycling_data::CyclingState;

static void crank_tests() {
  CrankSynthesizer crank;
  assert(crank.measurement(150, NAN, 0) == Bytes({0, 0, 150, 0})); // No crank data before pedalling.
  CyclingState state;
  // 90 RPM sampled at irregular intervals recovers 90 RPM once revolutions complete.
  uint32_t now = 1000;
  for (uint32_t step : {0u, 700u, 450u, 900u, 650u, 800u, 500u, 1000u}) {
    now += step;
    assert(state.accept(crank.measurement(200, 90, now), now));
  }
  assert(std::fabs(state.cadence(now) - 90) < 1.5f && state.power(now) == 200);
  // Zero cadence freezes counters; receivers then report zero RPM.
  auto frozen = crank.measurement(0, 0, now + 1000);
  for (uint32_t t = now + 2000; t <= now + 4000; t += 1000) {
    assert(crank.measurement(0, 0, t) == frozen);
    assert(state.accept(frozen, t));
  }
  assert(state.cadence(now + 4000) == 0);
  // A restart (source lost) does not integrate the gap as revolutions.
  crank.restart();
  auto resumed = crank.measurement(100, 60, now + 60000);
  assert(Bytes(resumed.begin() + 4, resumed.end()) == Bytes(frozen.begin() + 4, frozen.end()));
  auto next = crank.measurement(100, 60, now + 61000);
  assert(static_cast<uint16_t>(next[4] | next[5] << 8) == static_cast<uint16_t>(frozen[4] | frozen[5] << 8) + 1);
  // Long uptimes keep 1/1024 s event times precise.
  CrankSynthesizer late;
  CyclingState late_state;
  for (uint32_t t = 3600000000u; t <= 3600010000u; t += 250)
    assert(late_state.accept(late.measurement(250, 80, t), t));
  assert(std::fabs(late_state.cadence(3600010000u) - 80) < 1.0f);
}

static void source_tests() {
  esphome::ant_cycling::AntCycling source;
  esphome::sensor::Sensor power, cadence;
  float published_power = 0, published_cadence = 0;
  power.add_on_state_callback([&](float x) { published_power = x; });
  cadence.add_on_state_callback([&](float x) { published_cadence = x; });
  source.set_power_sensor(&power);
  source.set_cadence_sensor(&cadence);
  for (esphome::test_clock_ms = 1000; esphome::test_clock_ms <= 6000; esphome::test_clock_ms += 500)
    source.accept(240, 75);
  source.loop();
  assert(published_power == 240 && std::fabs(published_cadence - 75) < 1.5f);
  assert(source.indoor_bike_measurement(140)[6] == 240 && source.indoor_bike_measurement(140)[8] == 140);
  source.accept(NAN, NAN);
  assert(std::isnan(published_power) && std::isnan(published_cadence) && std::isnan(source.power()));
  assert(source.power_measurement() == Bytes({0, 0, 0, 0}));
  source.accept(180, NAN); // Power without cadence (ANT+ 0xFF) still feeds DirCon.
  assert(source.power() == 180 && std::isnan(source.cadence()));
  source.accept(5000, 80);
  assert(source.power() == 5000);
  source.accept(-1e9f, 80); // Out-of-range floats saturate instead of overflowing.
  assert(source.power() == -32768);
}

int main() {
  crank_tests();
  source_tests();
  std::cout << "ant_cycling_test passed\n";
}
