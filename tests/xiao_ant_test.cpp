#include "esphome/components/xiao_ant/xiao_ant.h"
#include "firmware/xiao-ant/src/telemetry.h"
#include <cassert>
#include <cmath>
#include <iostream>
namespace esphome { uint32_t test_clock_ms = 0; }

static void bridge_tests() {
  tm_frame_t frame;
  assert(bridge_tm_parse("[TM:00850:-010:00152:03]", &frame));
  assert(frame.speed == 850 && frame.incline == -10 && frame.distance == 152 && frame.flags == 3);
  for (auto line : {"", "[TM:850:0:152:03]junk", "[TM:NaN:0:1:03]", "[TM:-1:0:1:03]",
                    "[TM:850:0:100000:03]", "[TM:850:0:152:GG]", "[TM:850:0:152]"})
    assert(!bridge_tm_parse(line, &frame));
  ant_sensor_frame_t sensor;
  assert(bridge_sensor_parse("[HR:12345:150:65535]", "HR", &sensor));
  assert(sensor.device == 12345 && sensor.value == 150 && sensor.sequence == 65535);
  assert(bridge_sensor_parse("[CAD:12345:1700:0]", "CAD", &sensor));
  assert(!bridge_sensor_parse("[CAD:0:1700:0]", "CAD", &sensor));
  assert(!bridge_sensor_parse("[HR:123:150:65536]", "HR", &sensor));
  assert(!bridge_sensor_parse("[HR:123:150:1]junk", "HR", &sensor));

  bridge_state_t state{};
  assert(bridge_stale(&state, 0));
  assert(bridge_tm_parse("[TM:00850:0000:00152:03]", &frame));
  bridge_update(&state, &frame, 100);
  assert(bridge_speed256(&state, 100) == 604);  // 8.50 km/h = ~2.36 m/s.
  assert(state.distance16 == 152 * 16);
  assert(!bridge_stale(&state, 2600) && bridge_stale(&state, 2601));
  assert(bridge_speed256(&state, 2601) == 0);
  assert(bridge_cadence16(1700) == 85 * 16);
  state.cadence16 = bridge_cadence16(1700);
  state.last_tick_ms = 100;
  bridge_tick(&state, 121);
  bridge_tick(&state, 142);
  assert(state.time_ms == 42); // Preserve fractional ANT time between updates.
  frame.distance = 153;
  bridge_update(&state, &frame, 150);
  frame.distance = 0;
  bridge_update(&state, &frame, 200);
  frame.distance = 1;
  bridge_update(&state, &frame, 250);
  assert(state.distance16 == 154 * 16); // Workout reset cannot move ANT counters backwards.
  state.last_frame_ms = 0xfffffff0;
  assert(!bridge_stale(&state, 0x10));
}

static void freshness_tests() {
  esphome::xiao_ant::XiaoAnt bridge;
  bridge.set_devices(12345, 54321);
  bridge.set_timeout(5000);
  float hr = 0, cadence = 0;
  int hr_updates = 0;
  bridge.get_heart_rate_trigger()->add_callback([&](float x) { hr = x; ++hr_updates; });
  bridge.get_cadence_trigger()->add_callback([&](float x) { cadence = x; });
  bridge.setup();
  assert(std::isnan(hr) && std::isnan(cadence));
  bridge.accept_line("[HR:999:150:1]");
  bridge.accept_line("[HR:12345:0:1]");
  bridge.accept_line("[HR:12345:256:1]");
  assert(hr_updates == 1);
  esphome::test_clock_ms = 100;
  bridge.accept_line("[HR:12345:150:65535]");
  bridge.accept_line("[CAD:54321:1700:65535]");
  assert(hr == 150 && cadence == 170);
  esphome::test_clock_ms = 5000;
  bridge.accept_line("[HR:12345:150:65535]"); // Replayed packets do not extend freshness.
  bridge.loop();
  assert(hr == 150 && hr_updates == 2);
  esphome::test_clock_ms = 5101;
  bridge.loop();
  assert(std::isnan(hr) && std::isnan(cadence) && std::isnan(esphome::xiao_ant::cadence_spm));
  bridge.accept_line("[HR:12345:150:65535]");
  assert(std::isnan(hr));
  bridge.accept_line("[HR:12345:155:0]");
  assert(hr == 155); // Sequence wrap is accepted.
  bridge.accept_line("[HR:12345:156:1]");
  assert(hr == 156);
  bridge.accept_line("[HR:12345:140:0]");
  assert(hr == 156); // Older packets cannot replace the latest sample.
  bridge.accept_line("[ANT BOOT node_start=ok]");
  assert(std::isnan(hr));
  bridge.accept_line("[HR:12345:150:0]");
  assert(hr == 150); // A bridge reboot resets sequence tracking explicitly.
}

int main() {
  bridge_tests();
  freshness_tests();
  std::cout << "xiao_ant_test passed\n";
}
