#include "esphome/components/ble_cadence/ble_cadence.h"
#include <cassert>
#include <iostream>
#include <vector>
using Bytes = std::vector<uint8_t>;
namespace esphome { uint32_t test_clock_ms = 0; }

static void ble_cadence_tests() {
  using esphome::ble_cadence::parse_measurement;
  assert(parse_measurement({0, 0, 0, 170}) == 170);
  assert(parse_measurement({4, 0, 0, 0}) == 0);
  assert(parse_measurement({1, 0, 0, 171, 1, 0}) == 171);
  assert(parse_measurement({2, 0, 0, 172, 1, 0, 0, 0}) == 172);
  assert(parse_measurement({7, 0, 0, 173, 1, 0, 1, 0, 0, 0}) == 173);
  for (const Bytes &data : {Bytes{}, Bytes{0, 0, 0}, Bytes{1, 0, 0, 170},
                            Bytes{2, 0, 0, 170, 1, 0}, Bytes{8, 0, 0, 170}, Bytes{0, 0, 0, 170, 0}})
    assert(std::isnan(parse_measurement(data)));
  esphome::sensor::Sensor source;
  esphome::ble_cadence::BleCadence bridge;
  bridge.set_source(&source);
  float cadence = 0;
  bridge.get_cadence_trigger()->add_callback([&](float x) { cadence = x; });
  esphome::test_clock_ms = 100;
  bridge.setup();
  assert(std::isnan(cadence));
  source.publish_state(170);
  assert(cadence == 170 && esphome::ble_cadence::cadence_spm == 170);
  esphome::test_clock_ms = 5100;
  bridge.loop();
  assert(cadence == 170);
  esphome::test_clock_ms = 5101;
  bridge.loop();
  assert(std::isnan(cadence) && std::isnan(esphome::ble_cadence::cadence_spm));
  source.publish_state(175);
  assert(cadence == 175);
  source.publish_state(NAN);
  assert(std::isnan(cadence)); // Disconnect invalidates the output immediately.
  source.publish_state(0);
  assert(cadence == 0);
  source.publish_state(256);
  assert(std::isnan(cadence));
  esphome::test_clock_ms = 0xfffffff0;
  source.publish_state(180);
  esphome::test_clock_ms = 0x10;
  bridge.loop();
  assert(cadence == 180);
}

int main() {
  ble_cadence_tests();
  std::cout << "ble_cadence_test passed\n";
}
