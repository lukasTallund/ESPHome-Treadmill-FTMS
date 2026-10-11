#include "esphome/components/xiao_ant/xiao_ant.h"
#include "firmware/xiao-ant/src/telemetry.h"
#include <array>
#include <cassert>
#include <cmath>
#include <cstring>
#include <string>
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
  ant_power_frame_t power;
  assert(bridge_power_parse("[PWR:4321:250:90:7]", &power));
  assert(power.device == 4321 && power.power == 250 && power.cadence == 90 && power.sequence == 7);
  assert(bridge_power_parse("[PWR:4321:0:255:0]", &power) && power.cadence == BRIDGE_CADENCE_UNAVAILABLE);
  for (auto line : {"[PWR:0:250:90:7]", "[PWR:4321:4001:90:7]", "[PWR:4321:250:256:7]",
                    "[PWR:4321:250:90:65536]", "[PWR:4321:250:90]", "[PWR:4321:250:90:7]x", "[PWR:4321:-1:90:7]"})
    assert(!bridge_power_parse(line, &power));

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

static void power_page_tests() {
  auto page = [](uint8_t event, uint16_t accumulated, uint16_t instantaneous, uint8_t cadence) {
    return std::array<uint8_t, 8>{0x10, event, 0xff, cadence, uint8_t(accumulated), uint8_t(accumulated >> 8),
                                  uint8_t(instantaneous), uint8_t(instantaneous >> 8)};
  };
  power_state_t state{};
  power_report_t report;
  auto other = page(1, 0, 0, 0);
  other[0] = 0x12;
  assert(!bridge_power_page(&state, other.data(), 0, &report));
  assert(bridge_power_page(&state, page(10, 1000, 210, 88).data(), 0, &report));
  assert(report.watts == 210 && report.cadence == 88); // First page: instantaneous power.
  assert(!bridge_power_page(&state, page(10, 1000, 210, 88).data(), 250, &report));
  // Missed pages: average power over all events since the last one seen.
  assert(bridge_power_page(&state, page(13, 1000 + 3 * 250 + 1, 260, 90).data(), 1000, &report));
  assert(report.watts == 250 && report.cadence == 90);
  // Event and accumulated power counters roll over.
  state.event = 255;
  state.accumulated = 65500;
  assert(bridge_power_page(&state, page(1, 164, 0, 91).data(), 1250, &report) && report.watts == 100);
  assert(bridge_power_page(&state, page(2, 164 + 9000, 0, 0xff).data(), 1500, &report));
  assert(report.watts == BRIDGE_POWER_MAX && report.cadence == BRIDGE_CADENCE_UNAVAILABLE);
  // Repeated pages (stopped pedalling) coast to zero once per second after 3 s.
  auto stopped = page(2, 164 + 9000, 300, 70);
  assert(!bridge_power_page(&state, stopped.data(), 4499, &report));
  assert(bridge_power_page(&state, stopped.data(), 4500, &report) && report.watts == 0 && report.cadence == 0);
  assert(!bridge_power_page(&state, stopped.data(), 5499, &report));
  assert(bridge_power_page(&state, stopped.data(), 5500, &report) && report.watts == 0);
  state.seen = false; // Channel closed: resume from instantaneous power.
  assert(bridge_power_page(&state, page(2, 0, 180, 60).data(), 6000, &report) && report.watts == 180);
}

static void config_tests() {
  bridge_config_t config{BRIDGE_ROLE_HR | BRIDGE_ROLE_POWER | BRIDGE_ROLE_FOOTPOD, 0, 0, 54321, 23063}, parsed{};
  char line[48];
  bridge_config_format(&config, line, sizeof(line));
  assert(std::string(line) == "[CFG:0D:0:0:54321:23063]\n");
  line[strlen(line) - 1] = 0; // The firmware strips LF before parsing.
  assert(bridge_config_parse(line, &parsed));
  assert(parsed.roles == config.roles && parsed.hr == 0 && parsed.cadence == 0 && parsed.power == 54321 &&
         parsed.footpod == 23063);
  assert(bridge_config_parse("[CFG:1F:0:0:0:0]", &parsed) && parsed.roles == 0x1F);  // scan role fits
  for (auto bad : {"[CFG:100:0:0:0:0]", "[CFG:0F:0:0:0]", "[CFG:0F:0:0:0:65536]", "[CFG:0F:0:0:0:0]x",
                   "[CFG:0F:-1:0:0:0]", "[TM:00850:0000:00152:03]"})
    assert(!bridge_config_parse(bad, &parsed));

  // The ESP32 owns the configuration: sent at setup, after XIAO boots and every 5 s.
  esphome::uart::UARTComponent uart;
  esphome::xiao_ant::XiaoAnt bridge;
  bridge.set_uart(&uart);
  bridge.enable_heart_rate(0);
  bridge.enable_power(54321);
  bridge.enable_footpod(0);
  esphome::test_clock_ms = 20000;
  bridge.setup();
  assert(uart.written == "[CFG:0D:0:0:54321:0]\n");
  esphome::test_clock_ms = 24999;
  bridge.loop();
  assert(uart.written.size() == 21);
  esphome::test_clock_ms = 25000;
  bridge.loop();
  assert(uart.written.size() == 42);
  bridge.accept_line("[ANT BOOT node_start=ok config=waiting]");
  assert(uart.written.size() == 63);

  // A wildcard accepts the device the XIAO paired with, and a new device
  // restarts sequence tracking instead of being rejected as a replay.
  float hr = 0, cadence = 0;
  bridge.get_heart_rate_trigger()->add_callback([&](float x) { hr = x; });
  bridge.get_cadence_trigger()->add_callback([&](float x) { cadence = x; });
  bridge.accept_line("[HR:777:140:9]");
  assert(hr == 140);
  bridge.accept_line("[HR:888:150:3]");
  assert(hr == 150);
  bridge.accept_line("[CAD:999:1700:1]"); // Cadence role disabled.
  assert(cadence == 0);
  esphome::xiao_ant::XiaoAnt unconfigured;
  unconfigured.setup(); // No UART: nothing to send, nothing enabled.
  assert(unconfigured.config_line() == "[CFG:00:0:0:0:0]\n");
}

static void extension_tests() {
  // Strap battery (HR page 7) and extended data in the firmware.
  uint8_t percent = 0;
  const uint8_t battery_page[8] = {0x87, 64, 0x1F, 0x23, 0, 0, 0, 70};
  assert(bridge_hr_battery(battery_page, &percent) && percent == 64);
  const uint8_t unknown[8] = {0x07, 0xFF, 0, 0, 0, 0, 0, 70};
  const uint8_t hr_page[8] = {0x04, 0, 0, 0, 0, 0, 0, 70};
  assert(!bridge_hr_battery(unknown, &percent) && !bridge_hr_battery(hr_page, &percent));
  const uint8_t ext[7] = {0x7E, 0xF9, 120, 0x01, 0x20, (uint8_t)-55, 0};
  auto both = bridge_ext_parse(BRIDGE_EXT_DEVICE_ID | BRIDGE_EXT_RSSI, ext);
  assert(both.has_id && both.device == 0xF97E && both.type == 120 && both.transmission == 1);
  assert(both.has_rssi && both.rssi == -55);
  auto rssi_only = bridge_ext_parse(BRIDGE_EXT_RSSI, ext + 4);
  assert(!rssi_only.has_id && rssi_only.has_rssi && rssi_only.rssi == -55);
  assert(!bridge_ext_parse(0, ext).has_id && !bridge_ext_parse(0, ext).has_rssi);

  // Scan rate limit: once per device every 2 s; a full table evicts the oldest.
  scan_table_t table{};
  assert(bridge_scan_should_report(&table, 1, 120, 0));
  assert(!bridge_scan_should_report(&table, 1, 120, 1999));
  assert(bridge_scan_should_report(&table, 1, 11, 1999));  // same number, other device type
  assert(bridge_scan_should_report(&table, 1, 120, 2000));
  for (uint16_t d = 100; d < 100 + BRIDGE_SCAN_SLOTS; ++d) assert(bridge_scan_should_report(&table, d, 124, 3000 + d));
  assert(bridge_scan_should_report(&table, 1, 120, 3500));  // evicted, reported again

  // UART lines on the ESP32 side.
  ant_battery_frame_t battery;
  assert(bridge_battery_parse("[HRB:63870:64]", &battery) && battery.device == 63870 && battery.percent == 64);
  for (auto bad : {"[HRB:63870:101]", "[HRB:0:50]", "[HRB:63870:50]x", "[HRB:63870]"})
    assert(!bridge_battery_parse(bad, &battery));
  ant_scan_frame_t scan;
  assert(bridge_scan_parse("[SCAN:63870:120:1:-55:0400000000000046]", &scan));
  assert(scan.device == 63870 && scan.type == 120 && scan.transmission == 1 && scan.rssi == -55);
  assert(std::string(scan.page) == "0400000000000046");
  assert(bridge_scan_parse("[SCAN:5:11:5:0:10FF5AFF3412C800]", &scan) && scan.rssi == 0);
  for (auto bad : {"[SCAN:1:2:3:-55:04000000000000]", "[SCAN:1:2:3:-55:0400000000000046]x",
                   "[SCAN:1:2:3:x:0400000000000046]", "[SCAN:1:2:3:-55:04000000000000zz]"})
    assert(!bridge_scan_parse(bad, &scan));

  esphome::uart::UARTComponent uart;
  esphome::xiao_ant::XiaoAnt bridge;
  bridge.set_uart(&uart);
  bridge.enable_heart_rate(63870);
  float battery_level = NAN;
  int scans = 0, scan_type = 0;
  std::string scan_page;
  bridge.get_battery_trigger()->add_callback([&](float x) { battery_level = x; });
  bridge.get_scan_trigger()->add_callback([&](int, int type, int, std::string page) { ++scans; scan_type = type; scan_page = page; });
  bridge.setup();
  bridge.accept_line("[HRB:11111:20]");  // another strap
  assert(std::isnan(battery_level));
  bridge.accept_line("[HRB:63870:64]");
  assert(battery_level == 64);
  bridge.accept_line("[SCAN:54321:11:5:-70:10FF5AFF3412C800]");
  assert(scans == 1 && scan_type == 11 && scan_page == "10FF5AFF3412C800");
  uart.written.clear();
  bridge.set_scan(true);
  assert(uart.written == "[CFG:11:63870:0:0:0]\n");
  bridge.set_scan(false);
  assert(uart.written.substr(uart.written.size() - 21) == "[CFG:01:63870:0:0:0]\n");
}

static void freshness_tests() {
  esphome::xiao_ant::XiaoAnt bridge;
  bridge.enable_heart_rate(12345);
  bridge.enable_cadence(54321);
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

  esphome::xiao_ant::XiaoAnt bike;
  bike.enable_heart_rate(12345);
  bike.set_timeout(5000);
  float watts = 0, rpm = 0;
  int power_updates = 0;
  bike.get_power_trigger()->add_callback([&](float w, float r) { watts = w; rpm = r; ++power_updates; });
  esphome::test_clock_ms = 10000;
  bike.setup();
  assert(std::isnan(watts) && std::isnan(rpm));
  bike.accept_line("[PWR:4321:250:90:1]"); // Power disabled until a device ID is configured.
  assert(std::isnan(watts));
  bike.accept_line("[CAD:0:1700:1]");
  bike.enable_power(4321);
  bike.accept_line("[PWR:4321:250:90:1]");
  assert(watts == 250 && rpm == 90);
  bike.accept_line("[PWR:4321:300:255:2]");
  assert(watts == 300 && std::isnan(rpm));
  bike.accept_line("[PWR:4321:310:80:2]");
  bike.accept_line("[PWR:1111:310:80:3]");
  assert(watts == 300 && power_updates == 3);
  esphome::test_clock_ms = 15001;
  bike.loop();
  assert(std::isnan(watts) && power_updates == 4);
  bike.accept_line("[PWR:4321:200:70:3]");
  assert(watts == 200);
  bike.accept_line("[ANT BOOT node_start=ok power_device=4321]");
  assert(std::isnan(watts));
  bike.accept_line("[PWR:4321:150:60:0]");
  assert(watts == 150);
}

int main() {
  bridge_tests();
  power_page_tests();
  config_tests();
  extension_tests();
  freshness_tests();
  std::cout << "xiao_ant_test passed\n";
}
